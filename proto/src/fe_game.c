/* The game behind the front-end layouts: catalogues (nfs5.car, nfs5.trk at their original record offsets),
 * the race setup and the accessors/callbacks the layouts name. Value ranges, defaults and value strings are the
 * original's (Porsche.exe accessor registrations, e.g. Game.NumOpponents 0..7 default 4 [0x4e5520],
 * Track1.Laps strings 420.. default 3 laps [0x5b9650], Track1.Traffic 403/402/401/400 [0x5b9628],
 * Track1.Direction 410..413 [0x5b963c], difficulty 450..452 [0x5d9f08]). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
int sceIoMkdir(const char *dir, int mode);   /* pspiofilemgr.h clashes with the s16/s32 helpers */
int sceIoRemove(const char *file);
#include "fe.h"
#include "game.h"
#include "fe_game.h"
#include "car3d.h"
#include "factory.h"
#include "replay.h"
#include "movie.h"

int g_fe_no_movies;   /* autotest `movies 0`: film boxes stay empty */

FeRace g_race;
static char s_base[256];
const char *fg_base(void) { return s_base; }

/* ------------------------------------------------------------------ catalogues */
#define CAR_REC 0x670
#define TRK_REC 0x4a8
static uint8_t *s_cars, *s_trks;
static int s_ncars, s_ntrks;

static void *load(const char *rel, int *n) {
    char p[320];
    snprintf(p, sizeof(p), "%sdata/fe/%s", s_base, rel);
    FILE *f = fopen(p, "rb");
    if (!f) return NULL;
    fseek(f, 0, SEEK_END);
    *n = ftell(f);
    fseek(f, 0, SEEK_SET);
    void *b = malloc(*n);
    if (b && fread(b, 1, *n, f) != (size_t)*n) { free(b); b = NULL; }
    fclose(f);
    return b;
}
void *fg_load(const char *rel, int *n) { return load(rel, n); }

static int16_t s16(const uint8_t *p) { int16_t v; memcpy(&v, p, 2); return v; }
static int32_t s32(const uint8_t *p) { int32_t v; memcpy(&v, p, 4); return v; }
const uint8_t *fg_car(int i) { return i >= 0 && i < s_ncars ? s_cars + i * CAR_REC : NULL; }
const uint8_t *fg_trk(int i) { return i >= 0 && i < s_ntrks ? s_trks + i * TRK_REC : NULL; }
int fg_ncars(void) { return s_ncars; }
int fg_ntrks(void) { return s_ntrks; }

/* car record fields (Porsche.exe CCarList, 0x670 bytes) */
const char *fg_car_name(int i) { const uint8_t *r = fg_car(i); return r ? (const char *)r + 2 : ""; }
const char *fg_car_model(int i) { const uint8_t *r = fg_car(i); return r ? (const char *)r + 0x7f : ""; }
const char *fg_car_sim(int i) { const uint8_t *r = fg_car(i); return r ? (const char *)r + 0xb1 : ""; }
int fg_car_style(int i) { const uint8_t *r = fg_car(i); return r ? s16(r + 0x1c0) : 0; }   /* body style (.tpg style k+1) */
int fg_car_kind(int i) { const uint8_t *r = fg_car(i); return r ? s16(r + 0x1f4) : -1; }   /* 0 car, 1 cop, 2 traffic */
int fg_car_avail(int i) { const uint8_t *r = fg_car(i); return r ? s16(r + 0x204) : 3; }  /* 0 quick race, 1 owned only, 2/3 no */
int fg_car_year(int i) { const uint8_t *r = fg_car(i); return r ? s16(r + 0x1f8) : 0; }
int fg_car_price(int i) { const uint8_t *r = fg_car(i); return r ? s32(r + 0x208) : 0; }
/* paint options: u16 count at +0x3e6, 16-byte entries from +0x3e8: u32 flags, body, trim 1, trim 2 (bytes A R G B) */
int fg_car_colours(int i) {
    const uint8_t *r = fg_car(i);
    int n = r ? s16(r + 0x3e6) : 0;
    return n < 1 ? 1 : n > 19 ? 19 : n;
}
uint32_t fg_car_colour_rgb(int i, int k) {
    const uint8_t *r = fg_car(i);
    k &= 0xff;   /* paint codes carry the stripe choices above the body entry */
    if (!r || k < 0 || k >= fg_car_colours(i)) return 0xC0C0C0;
    const uint8_t *e = r + 0x3e8 + k * 16 + 4;
    return e[1] | e[2] << 8 | e[3] << 16;
}
/* interior colour k of a catalogue car (+0x528 count, 16-byte entries from +0x530: bytes A R G B); a car without
   a list gets a neutral grey */
uint32_t fg_car_interior_rgb(int i, int k) {
    const uint8_t *r = fg_car(i);
    int n = r ? r[0x528] | r[0x529] << 8 : 0;
    if (!r || n <= 0) return 0x707070;
    if (k < 0 || k >= n) k = 0;
    const uint8_t *e = r + 0x530 + k * 16;
    return e[1] | e[2] << 8 | e[3] << 16;
}
int fg_race_number(int interior) { return interior < 0 ? -1 : ((interior >> 8) & 0xff) - 1; }
int g_player_interior = -1;   /* interior colour index of the player's car (career), -1 = the first */
int g_player_pcode = -1;
/* colour entries (+0x3e8, 16 bytes): pad, body, stripe 1, stripe 2, each A R G B; the paint shop's ExtColour,
   S1Colour and S2Colour lists all index them (0x4f0c60 / 0x4f0da0 / 0x4f0e60: +0x3ec / +0x3f0 / +0x3f4) */
uint32_t fg_car_stripe_rgb(int i, int k, int which) {
    const uint8_t *r = fg_car(i);
    if (!r || k < 0 || k >= fg_car_colours(i) || which < 1 || which > 2) return 0xC0C0C0;
    const uint8_t *e = r + 0x3e8 + k * 16 + 4 + 4 * which;
    return e[1] | e[2] << 8 | e[3] << 16;
}
void fg_livery(int cat, uint32_t rgb, int pcode, int interior, uint32_t col[4], int *pkg) {
    int k = -1;
    rgb &= 0xFFFFFF;
    if (pcode >= 0) k = pcode & 0xff;
    else
        for (int j = 0; j < fg_car_colours(cat); j++)
            if (fg_car_colour_rgb(cat, j) == rgb) { k = j; break; }
    int s1 = pcode >= 0 && (pcode >> 8 & 0xff) ? (pcode >> 8 & 0xff) - 1 : k;
    int s2 = pcode >= 0 && (pcode >> 16 & 0xff) ? (pcode >> 16 & 0xff) - 1 : k;
    col[0] = rgb;
    col[1] = s1 >= 0 ? fg_car_stripe_rgb(cat, s1, 1) : rgb;
    col[2] = s2 >= 0 ? fg_car_stripe_rgb(cat, s2, 2) : rgb;
    col[3] = fg_car_interior_rgb(cat, interior < 0 ? interior : interior & 0xff);   /* bits 8..15: race number */
    *pkg = pcode >= 0 ? (pcode >> 24) & 15 : 0;
}
const char *fg_trk_name(int i) { const uint8_t *r = fg_trk(i); return r ? (const char *)r + 8 : ""; }
int fg_trk_title(int i) { const uint8_t *r = fg_trk(i); return r ? s32(r + 4) : -1; }
int fg_trk_unlock(int i) { const uint8_t *r = fg_trk(i); return r ? s16(r + 0x6c) : 3; }
int fg_trk_circuit(int i) { const uint8_t *r = fg_trk(i); return r ? s16(r + 0x6e) == 1 : 0; }
int fg_trk_difficulty(int i) { const uint8_t *r = fg_trk(i); return r ? s32(r + 0x78) : 0; }
int fg_trk_record(int i) { const uint8_t *r = fg_trk(i); return r ? s32(r + 0x1f8) : 0; }   /* 1/64 s */
const char *fg_trk_holder(int i) { const uint8_t *r = fg_trk(i); return r ? (const char *)r + 0x1b0 : ""; }

/* ------------------------------------------------------------------ lists */
/* GenericCar.Car (0x4f3e40): category-0 cars available in quick race (+0x204 == 0) or with the "all cars"
   cheat; zMergedList.Car = owned cars + that list. OpponentCar.Car: category-0 cars with a model. */
static int s_qcar[160], s_nqcar, s_ocar[160], s_nocar, s_qtrk[16], s_nqtrk;
static int s_all_cars;

int fg_model_available(const char *model);   /* main.c: a converted model exists */

static void build_lists(void) {
    s_nqcar = s_nocar = 0;
    for (int i = 0; i < s_ncars; i++) {
        if (fg_car_kind(i) != 0 || !fg_model_available(fg_car_model(i))) continue;
        int a = fg_car_avail(i);
        if ((a == 0 || s_all_cars || fg_car_owned(i)) && a != 3) s_qcar[s_nqcar++] = i;
        s_ocar[s_nocar++] = i;
    }
    s_nqtrk = 0;
    for (int i = 0; i < s_ntrks; i++)
        if (fg_trk_unlock(i) != 3 || fg_trk_unlocked(i) || s_all_cars) s_qtrk[s_nqtrk++] = i;
}

static int find_idx(const int *list, int n, int v) {
    for (int i = 0; i < n; i++) if (list[i] == v) return i;
    return 0;
}

static int wrap(int v, int d, int n) { return n > 0 ? ((v + d) % n + n) % n : 0; }

/* ------------------------------------------------------------------ track records */
/* As the original (0x4fae20 / 0x4fafc0 / 0x4fb1a0): the records live in a copy of nfs5.trk in the save folder,
   8 entries per track at +0x1b0 (0x4c bytes: name[0x14], car[0x34], time u32 1/64 s), sorted. RESETRECORDS copies
   the original file back. */
#define REC_OFS 0x1b0
#define REC_SIZE 0x4c

static void records_path(char *p, int n) { snprintf(p, n, "%ssave/nfs5.trk", s_base); }

static void records_load(void) {
    char p[320];
    records_path(p, sizeof(p));
    FILE *f = fopen(p, "rb");
    if (!f) return;
    fseek(f, 0, SEEK_END);
    int n = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (n == s_ntrks * TRK_REC) {
        uint8_t *b = malloc(n);
        if (b && fread(b, 1, n, f) == (size_t)n)
            for (int i = 0; i < s_ntrks; i++)
                memcpy(s_trks + i * TRK_REC + REC_OFS, b + i * TRK_REC + REC_OFS, 8 * REC_SIZE);
        free(b);
    }
    fclose(f);
}

static void records_save(void) {
    char p[320];
    snprintf(p, sizeof(p), "%ssave", s_base);
    sceIoMkdir(p, 0777);
    records_path(p, sizeof(p));
    FILE *f = fopen(p, "wb");
    if (!f) return;
    fwrite(s_trks, TRK_REC, s_ntrks, f);
    fclose(f);
}

static void records_reset(void) {
    int n;
    uint8_t *orig = load("nfs5.trk", &n);
    if (!orig) return;
    if (n == s_ntrks * TRK_REC) memcpy(s_trks, orig, n);
    free(orig);
    char p[320];
    records_path(p, sizeof(p));
    sceIoRemove(p);
}

/* entry k of track trk: time (1/64 s, 0 = none), name and car */
int record_entry(int trk, int direction, int k, char *name, char *car) {
    (void)direction;   /* one table per track, as the original */
    const uint8_t *r = fg_trk(trk);
    if (!r || k < 0 || k > 7) { name[0] = car[0] = 0; return 0; }
    const uint8_t *e = r + REC_OFS + k * REC_SIZE;
    snprintf(name, 21, "%.20s", (const char *)e);
    snprintf(car, 53, "%.52s", (const char *)e + 0x14);
    return s32(e + 0x48);
}

int record_time(int trk, int direction) { char a[24], b[56]; return record_entry(trk, direction, 0, a, b); }

/* 0x4fafc0: the first entry slower than t moves down; equal or faster entries stay ahead */
void record_submit(int trk, int direction, int t64, const char *name, const char *car) {
    (void)direction;
    uint8_t *r = (uint8_t *)fg_trk(trk);
    if (!r || t64 <= 0) return;
    int k = 0;
    while (s32(r + REC_OFS + k * REC_SIZE + 0x48) <= t64)
        if (++k > 7) return;
    uint8_t *base = r + REC_OFS;
    memmove(base + (k + 1) * REC_SIZE, base + k * REC_SIZE, (7 - k) * REC_SIZE);
    uint8_t *e = base + k * REC_SIZE;
    memset(e, 0, REC_SIZE);
    snprintf((char *)e, 0x14, "%s", name);
    snprintf((char *)e + 0x14, 0x34, "%s", car);
    memcpy(e + 0x48, &t64, 4);
    records_save();
}

/* ------------------------------------------------------------------ init */
int fg_init(const char *base) {
    strncpy(s_base, base, sizeof(s_base) - 1);
    int n;
    s_cars = load("nfs5.car", &n);
    s_ncars = s_cars ? n / CAR_REC : 0;
    s_trks = load("nfs5.trk", &n);
    s_ntrks = s_trks ? n / TRK_REC : 0;
    if (!s_ncars || !s_ntrks) return -1;
    records_load();
    career_init(base);
    factory_init();
    options_init(base);
    build_lists();
    memset(&g_race, 0, sizeof(g_race));
    g_race.opponents = 4;
    g_race.laps = 3;
    g_race.difficulty = 1;
    g_race.ko_opponents = 4;
    g_race.damage = 1;      /* Game.Damage default on [0x4e5520] */
    g_race.manual = 0;      /* automatic (user choice; the original's default index 0 is manual [0x5dab5c]) */
    g_race.track = s_qtrk[0];
    for (int k = 0; k < 8; k++) {   /* knockout races: the free tracks in turn, 2 laps on circuits */
        g_race.ko[k].track = s_qtrk[k % (s_nqtrk ? s_nqtrk : 1)];
        g_race.ko[k].laps = 2;
    }
    for (int i = 0; i < s_nqcar; i++)
        if (!strcmp(fg_car_sim(s_qcar[i]), "993coupe36") || !strcmp(fg_car_sim(s_qcar[i]), "Boxster25")) g_race.car = s_qcar[i];
    if (!s_nqcar) return -2;
    if (!fg_car(g_race.car)) g_race.car = s_qcar[0];
    return 0;
}

static int rnd(int n);
KoSession g_ko;

/* ------------------------------------------------------------------ helpers */
static void fmt_time(char *o, int n, int t64) {
    int cs = t64 * 100 / 64;
    snprintf(o, n, "%d:%02d.%02d", cs / 6000, cs / 100 % 60, cs % 100);
}

static int acc_is(const char *acc, const char *name) {
    size_t l = strlen(name);
    return !strncmp(acc, name, l) && (acc[l] == 0 || acc[l] == '(');
}
static const char *acc_param(const char *acc) {
    const char *p = strchr(acc, '(');
    return p ? p + 1 : "";
}

/* ------------------------------------------------------------------ accessors */
/* ---- in-race display options: the original Display.* accessors and their string lists (Porsche.exe 0x5b6c48..
   0x5b6d18); defaults from savedata/XXhud2XX.hud */
int g_disp[DISP_N] = {2, 0, 2, 1, 1, 0, 1, 1, 0, 0, 0, 1, 1, 1};
static const struct { const char *acc; int sid[5], n; } s_dispopt[DISP_N] = {
    {"Display.Speedometer", {1500, 1801, 1802}, 3}, {"Display.SpeedUnits", {1803, 1804}, 2},
    {"Display.Tach", {1500, 1801, 1802}, 3}, {"Display.Damage", {1500, 1805, 1806, 1807}, 4},
    {"Display.Map", {1500, 1808, 1809, 1830}, 4}, {"Display.MapScale", {1810, 1811, 1812, 1813, 1814}, 5},
    {"Display.OppList", {1500, 1832, 1833}, 3}, {"Display.SplitTimes", {1500, 1816, 1817, 1819}, 4},
    {"Display.DispCols", {1821, 1822, 1823}, 3}, {"Display.Translucency", {1501, 1500}, 2},
    {"Display.RearView", {1500, 1501}, 2}, {"Display.RecordTime", {1500, 1501}, 2},
    {"Display.Gear", {1500, 1501}, 2}, {"Display.ScreenLayout", {1824, 1825, 1826, 1827}, 4},
};
static int disp_find(const char *acc) {
    for (int i = 0; i < DISP_N; i++) if (acc_is(acc, s_dispopt[i].acc)) return i;
    return -1;
}

int fg_text(const char *acc, char *o, int n) {
    { int k = disp_find(acc); if (k >= 0) { snprintf(o, n, "%s", fe_str(s_dispopt[k].sid[g_disp[k]])); return 1; } }
    const char *prm = acc_param(acc);
    if (factory_text(acc, o, n)) return 1;
    if (showcase_text(acc, o, n)) return 1;
    if (compare_text(acc, o, n)) return 1;
    if (tune_text(acc, o, n)) return 1;
    if (chronicle_text(acc, o, n)) return 1;
    if (options_text(acc, o, n)) return 1;
    if (career_text(acc, o, n)) return 1;
    if (acc_is(acc, "Track1.Track") || acc_is(acc, "LoopedTrack.Track") || acc_is(acc, "Record.Track")) {
        int t = g_race.track;
        if (!strncmp(prm, "DIFFICULTY", 10)) snprintf(o, n, "%s", fe_str(450 + fg_trk_difficulty(t)));
        else if (!strncmp(prm, "RECORDTIME", 10)) {
            int r = record_time(t, g_race.direction);
            if (r > 0) fmt_time(o, n, r); else snprintf(o, n, "--:--.--");
        } else snprintf(o, n, "%s", fe_str(fg_trk_title(t)));
        return 1;
    }
    if (acc_is(acc, "Knockout.Track") || acc_is(acc, "Knockout.TrackNumber")) {
        /* Knockout.TrackNumber(<k>TRACKNAME|TRACKLAPS|TRACKTRAFFIC|TRACKDIRECTION|TRACKNUMBER): race k of the list;
           without a digit the selected race */
        int k = g_race.ko_sel;
        if (*prm >= '0' && *prm <= '9') { k = *prm - '0'; prm++; }
        o[0] = 0;
        if (k >= g_race.ko_opponents) return 1;   /* fewer races than list rows */
        const KoRound *kr = &g_race.ko[k];
        if (!strncmp(prm, "TRACKNUMBER", 11)) snprintf(o, n, "%d", k + 1);
        else if (!strncmp(prm, "TRACKLAPS", 9)) snprintf(o, n, "%s", fe_str(fg_trk_circuit(kr->track) ? 419 + kr->laps : 420));
        else if (!strncmp(prm, "TRACKTRAFFIC", 12)) snprintf(o, n, "%s", fe_str(403 - kr->traffic));
        else if (!strncmp(prm, "TRACKDIRECTION", 14)) snprintf(o, n, "%s", fe_str(410 + kr->direction));
        else if (!strncmp(prm, "DIFFICULTY", 10)) snprintf(o, n, "%s", fe_str(450 + fg_trk_difficulty(kr->track)));
        else if (!strncmp(prm, "RECORDTIME", 10)) {
            int r = record_time(kr->track, kr->direction);
            if (r > 0) fmt_time(o, n, r); else snprintf(o, n, "--:--.--");
        } else snprintf(o, n, "%s", fe_str(fg_trk_title(kr->track)));
        return 1;
    }
    if (acc_is(acc, "Knockout.Direction")) { snprintf(o, n, "%s", fe_str(410 + g_race.ko[g_race.ko_sel].direction)); return 1; }
    if (acc_is(acc, "Knockout.Traffic")) { snprintf(o, n, "%s", fe_str(403 - g_race.ko[g_race.ko_sel].traffic)); return 1; }
    if (acc_is(acc, "Knockout.Laps")) {
        const KoRound *kr = &g_race.ko[g_race.ko_sel];
        snprintf(o, n, "%s", fe_str(fg_trk_circuit(kr->track) ? 419 + kr->laps : 420));
        return 1;
    }
    if (acc_is(acc, "Track1.Direction")) { snprintf(o, n, "%s", fe_str(410 + g_race.direction)); return 1; }
    if (acc_is(acc, "Track1.Traffic")) { snprintf(o, n, "%s", fe_str(403 - g_race.traffic)); return 1; }
    if (acc_is(acc, "Track1.Laps")) {
        if (!fg_trk_circuit(g_race.track)) snprintf(o, n, "%s", fe_str(420));
        else snprintf(o, n, "%s", fe_str(419 + g_race.laps));
        return 1;
    }
    if (acc_is(acc, "Game.NumOpponents")) { snprintf(o, n, "%d", g_race.opponents); return 1; }
    if (acc_is(acc, "Game.NumKOOpponents")) { snprintf(o, n, "%d", g_race.ko_opponents); return 1; }
    if (acc_is(acc, "Game.Difficutly")) { snprintf(o, n, "%s", fe_str(450 + g_race.difficulty)); return 1; }
    if (acc_is(acc, "zMergedList.Car") || acc_is(acc, "GenericCar.Car") || acc_is(acc, "CARSETTINGS.CAR")) {
        snprintf(o, n, "%s", fg_car_name(g_race.car));
        return 1;
    }
    if (acc_is(acc, "OpponentCar.Car")) {   /* 0x4f4fa0: same car, same era, same class, same era/class, random */
        static const int ids[5] = {640, 642, 643, 644, 641};
        snprintf(o, n, "%s", fe_str(ids[g_race.opp_mode % 5]));
        return 1;
    }
    if (acc_is(acc, "GenericCar.Colour")) { snprintf(o, n, "%d", g_race.colour + 1); return 1; }
    if (acc_is(acc, "Game.Damage")) { snprintf(o, n, "%s", fe_str(1500 + g_race.damage)); return 1; }
    if (acc_is(acc, "Car.Traction")) { snprintf(o, n, "%s", fe_str(1500 + (g_race.traction && fg_car_has(g_race.car, acc)))); return 1; }
    if (acc_is(acc, "Car.ABS")) { snprintf(o, n, "%s", fe_str(1500 + (g_race.abs && fg_car_has(g_race.car, acc)))); return 1; }
    if (acc_is(acc, "Car.Roof")) { snprintf(o, n, "%s", fe_str(1509 + (g_race.roof && fg_car_has(g_race.car, acc)))); return 1; }
    if (acc_is(acc, "Car.Transmission")) { snprintf(o, n, "%s", fe_str(g_race.manual ? 560 : 561)); return 1; }
    return 0;
}

int fg_step(const char *acc, int d) {
    { int k = disp_find(acc); if (k >= 0) { g_disp[k] = (g_disp[k] + d + s_dispopt[k].n) % s_dispopt[k].n; options_save(); return 1; } }
    if (options_step(acc, d)) return 1;
    if (chronicle_step(acc, d)) return 1;
    if (compare_step(acc, d)) return 1;
    if (tune_step(acc, d)) return 1;
    if (career_step(acc, d)) return 1;
    if (acc_is(acc, "Track1.Track") || acc_is(acc, "LoopedTrack.Track")) {
        int i = find_idx(s_qtrk, s_nqtrk, g_race.track);
        for (int k = 0; k < s_nqtrk; k++) {
            i = wrap(i, d, s_nqtrk);
            if (!acc_is(acc, "LoopedTrack.Track") || fg_trk_circuit(s_qtrk[i])) break;
        }
        g_race.track = s_qtrk[i];
        return 1;
    }
    if (acc_is(acc, "Track1.Direction")) { g_race.direction = wrap(g_race.direction, d, 4); return 1; }
    if (acc_is(acc, "Track1.Traffic")) { g_race.traffic = wrap(g_race.traffic, d, 4); return 1; }
    if (acc_is(acc, "Track1.Laps")) { g_race.laps = wrap(g_race.laps - 1, d, 8) + 1; return 1; }
    KoRound *kr = &g_race.ko[g_race.ko_sel];
    if (acc_is(acc, "Knockout.Track")) { kr->track = s_qtrk[wrap(find_idx(s_qtrk, s_nqtrk, kr->track), d, s_nqtrk)]; return 1; }
    if (acc_is(acc, "Knockout.Direction")) { kr->direction = wrap(kr->direction, d, 4); return 1; }
    if (acc_is(acc, "Knockout.Traffic")) { kr->traffic = wrap(kr->traffic, d, 4); return 1; }
    if (acc_is(acc, "Knockout.Laps")) { kr->laps = wrap(kr->laps - 1, d, 8) + 1; return 1; }
    if (acc_is(acc, "Game.NumOpponents")) { g_race.opponents = wrap(g_race.opponents, d, 8); return 1; }
    if (acc_is(acc, "Game.NumKOOpponents")) {
        g_race.ko_opponents = wrap(g_race.ko_opponents - 1, d, 7) + 1;
        if (g_race.ko_sel >= g_race.ko_opponents) g_race.ko_sel = g_race.ko_opponents - 1;
        return 1;
    }
    if (acc_is(acc, "Game.Difficutly")) { g_race.difficulty = wrap(g_race.difficulty, d, 3); return 1; }
    if (acc_is(acc, "zMergedList.Car") || acc_is(acc, "GenericCar.Car")) {
        g_race.car = s_qcar[wrap(find_idx(s_qcar, s_nqcar, g_race.car), d, s_nqcar)];
        g_race.colour = 0;
        return 1;
    }
    if (acc_is(acc, "OpponentCar.Car")) { g_race.opp_mode = wrap(g_race.opp_mode, d, 5); return 1; }
    if (acc_is(acc, "GenericCar.Colour")) { g_race.colour = wrap(g_race.colour, d, fg_car_colours(g_race.car)); return 1; }
    if (acc_is(acc, "Game.Damage")) { g_race.damage ^= 1; return 1; }
    if (!fg_car_has(g_race.car, acc)) return 1;
    if (acc_is(acc, "Car.Traction")) { g_race.traction ^= 1; return 1; }
    if (acc_is(acc, "Car.ABS")) { g_race.abs ^= 1; return 1; }
    if (acc_is(acc, "Car.Roof")) { g_race.roof ^= 1; return 1; }
    if (acc_is(acc, "Car.Transmission")) { g_race.manual ^= 1; return 1; }
    return 0;
}

/* list boxes: test drive locations (Track1.Track as a ListBox: the quick race tracks) */
float fg_list_col(const char *acc, int k) {   /* < 0: left-aligned at the list's left edge */
    /* Track.Records: the trackrecords.lay column labels PLAYER / CAR / TIME (x 236 / 343 / 434 of the list 177..465) */
    if (acc_is(acc, "Track.Records")) { static const float c[3] = {0.205f, 0.576f, 0.892f}; return c[k % 3]; }
    /* advancedrepair.lay: part name, then DAMAGE / COST at x 520 of the list 101..~540 */
    if (acc_is(acc, "Parts.OwnedDamageRepairList") || acc_is(acc, "Parts.RepairShoppingList")) return k ? 0.95f : -1.0f;
    /* parts.lay: part name from the left, COST at x 492 of the list 102..539 */
    if (acc_is(acc, "Parts.AllParts") || acc_is(acc, "Parts.ShoppingList")) return k ? 0.892f : -1.0f;
    /* usedcars parts view: PART INVENTORY from the left, DAMAGE at x 487 of the list 101..539 */
    if (acc_is(acc, "Parts.UsedDamageList")) return k ? 0.881f : -1.0f;
    return (k + 0.5f) / 3.0f;
}

/* ------------------------------------------------------------------ saved replays (loadreplay screen) */
#define MAX_RPL 99
static char s_rpl[MAX_RPL][16];
static int s_nrpl = -1, s_rpl_sel;
char g_replay_path[320];   /* STARTREPLAY: the file main.c plays */

static void rpl_path(char *o, int n, int k) { snprintf(o, n, "%ssave/replay/%s.rpl", s_base, s_rpl[k]); }
static void rpl_scan(void) {
    char d[300];
    snprintf(d, sizeof(d), "%ssave/replay", s_base);
    s_nrpl = replay_list(d, s_rpl, MAX_RPL);
    if (s_rpl_sel >= s_nrpl) s_rpl_sel = s_nrpl ? s_nrpl - 1 : 0;
}

static int replay_callback(const char *cb) {
    if (!strcmp(cb, "STARTREPLAY")) {
        if (s_nrpl < 0) rpl_scan();
        if (!s_nrpl) return -1;
        rpl_path(g_replay_path, sizeof(g_replay_path), s_rpl_sel);
        return FE_REPLAY;
    }
    if (!strcmp(cb, "KILLREPLAY")) {   /* asks first (string 808), as the original */
        if (s_nrpl < 0) rpl_scan();
        if (s_nrpl) fe_confirm(fe_str(808), "KILLREPLAY!");
        return -1;
    }
    if (!strcmp(cb, "KILLREPLAY!")) {
        char p[320];
        rpl_path(p, sizeof(p), s_rpl_sel);
        remove(p);
        rpl_scan();
        return -1;
    }
    return CB_UNKNOWN;
}

int fg_list(const char *acc, int i, char *o, int n) {
    int r = options_list(acc, i, o, n);
    if (r >= 0) return r;
    if (acc_is(acc, "Replay.List")) {   /* file, track, length */
        if (s_nrpl < 0) rpl_scan();
        if (i >= 0 && i < s_nrpl) {
            char p[320];
            ReplayInfo in;
            rpl_path(p, sizeof(p), i);
            if (replay_peek(p, &in) == 0) {
                char tb[16];
                fmt_time(tb, sizeof(tb), (int)(in.len * 64.0f));
                snprintf(o, n, "%s	%s	%s", s_rpl[i], in.track, tb);
            } else snprintf(o, n, "%s", s_rpl[i]);
        }
        return s_nrpl;
    }
    if (acc_is(acc, "Track.Records")) {   /* the selected track's 8 records in its direction */
        if (i < 0 || i >= 8) return 8;
        char nm[24], car[56];
        int t = record_entry(g_race.track, g_race.direction, i, nm, car);
        char tb[16];
        if (t > 0) fmt_time(tb, sizeof(tb), t); else snprintf(tb, sizeof(tb), "--:--.--");
        snprintf(o, n, "%s	%s	%s", nm, car, tb);
        return 8;
    }
    if (acc_is(acc, "Track1.Track")) {
        if (i >= 0 && i < s_nqtrk) snprintf(o, n, "%s", fe_str(fg_trk_title(s_qtrk[i])));
        return s_nqtrk;
    }
    return career_list(acc, i, o, n);
}
int fg_list_sel(const char *acc, int set) {
    int r = options_list_sel(acc, set);
    if (r >= -1) return r;
    if (acc_is(acc, "Replay.List")) {
        if (s_nrpl < 0) rpl_scan();
        if (set >= 0 && set < s_nrpl) s_rpl_sel = set;
        return s_rpl_sel;
    }
    if (acc_is(acc, "Track1.Track")) {
        if (set >= 0 && set < s_nqtrk) g_race.track = s_qtrk[set];
        return find_idx(s_qtrk, s_nqtrk, g_race.track);
    }
    return career_list_sel(acc, set);
}

float fg_value(const char *acc) {
    float v = options_value(acc);
    if (v < 0) v = compare_value(acc);
    if (v < 0) v = tune_value(acc);
    return v >= 0 ? v : career_value(acc);
}

/* Car.ABS / Car.Traction / Car.Roof exist only when the car has them (record +0x2e2 / +0x2e3 / +0x1bf, the
   accessors' enable callbacks 0x4f1da0 / 0x4f1df0 / 0x4f1e40 force the value off otherwise) */
int fg_car_has(int cat, const char *acc) {
    const uint8_t *r = fg_car(cat);
    if (!r) return 0;
    if (acc_is(acc, "Car.ABS")) return r[0x2e2] != 0;
    if (acc_is(acc, "Car.Traction")) return r[0x2e3] != 0;
    if (acc_is(acc, "Car.Roof")) return r[0x1bf] != 0;
    return 1;
}

/* Controls sharing a place in the quick race / knockout car selection: the original shows the merged list's car
   setup button (ID_MERGEDLISTCARSETUP, "garage", string 14707) for a car of the player's garage and the colour box
   (GenericCar.Colour) for every other car, which cycles the colour in place */
int fg_visible(const FeCtl *c) {
    if (c->type == CT_GOTO && c->sid == 14707 && !strcmp(c->dest, "garage")) return fg_car_owned(g_race.car);
    if (c->type == CT_COLORBOX && acc_is(c->acc, "GenericCar.Colour")) return !fg_car_owned(g_race.car);
    return 1;
}

int fg_enabled(const FeCtl *c) {
    if (!fg_car_has(g_race.car, c->acc)) return 0;
    /* multiplayer is not part of the port */
    if (!strcmp(c->cb, "SETTYPEMULTIPLAYER")) return 0;
    { int e = chronicle_enabled(c); if (e >= 0) return e; }
    return career_enabled(c);
}

static float s_cred_y;   /* credits scroll position (below) */

void fg_enter(const char *screen, const char *cblist) {
    (void)cblist;
    build_lists();
    if (!strcmp(screen, "credits")) s_cred_y = -1;   /* start: the first line at the bottom of the oval */
    if (!strcmp(screen, "knockout")) g_ko.active = 0;   /* back at the setup: the series is over */
    if (!strcmp(screen, "loadreplay")) rpl_scan();
    career_enter(screen);
    factory_enter(screen);
    movie_close();   /* the next screen's film box opens its own */
}

int fg_can_race(const char *screen) { return factory_can_race(screen) || career_can_race(screen); }

/* ------------------------------------------------------------------ credits (credits.lay)
   The original's credits are festrings 6000..6467: '#' section title, '!' role, other lines names. They scroll
   up through the screen's movie oval; forwards / backwards jump a page. */
#define CRED_FIRST 6000
#define CRED_LAST 6467
static int s_cred_page;  /* pending page jump (+1 / -1) */

static void credits_draw(const FeCtl *c) {
    int lh = fe_font_line(5) + 1, n = CRED_LAST - CRED_FIRST + 1;
    int h = c->h, total = n * lh + h;
    if (s_cred_y < 0) {   /* skip the empty strings before the first line */
        int k = 0;
        while (k < n && !fe_str(CRED_FIRST + k)[0]) k++;
        s_cred_y = (float)(k * lh);
    }
    s_cred_y += 0.5f + s_cred_page * (h - 2 * lh);
    s_cred_page = 0;
    if (s_cred_y < 0) s_cred_y += total;
    if (s_cred_y >= total) s_cred_y = 0;
    for (int i = 0; i < n; i++) {
        int y = c->y + h - (int)s_cred_y + i * lh;
        if (y < c->y + 2 || y > c->y + h - lh - 2) continue;
        const char *t = fe_str(CRED_FIRST + i);
        if (!t[0]) continue;
        uint32_t col = 0xFFFFFFFF;
        if (t[0] == '#') { col = 0xFF00C0FF; t++; }        /* section: amber */
        else if (t[0] == '!') { col = 0xFF80D0FF; t++; }   /* role: light amber */
        /* fade at the top and bottom edges of the oval */
        int d = y - c->y < c->y + h - y ? y - c->y : c->y + h - y;
        int a = d < 3 * lh ? 255 * d / (3 * lh) : 255;
        fe_text(5, c->x + c->w / 2, y, t, (col & 0xFFFFFF) | (uint32_t)a << 24, 1);
    }
}

static int credits_callback(const char *cb) {
    if (!strcmp(cb, "CREDSFWD")) { s_cred_page = 1; return -1; }
    if (!strcmp(cb, "CREDSBACK")) { s_cred_page = -1; return -1; }
    return CB_UNKNOWN;
}

int fg_callback(const char *cb, const char *dest) {
    if (!cb[0]) return dest[0] ? career_goto(dest) : FE_NONE;
    if (credits_callback(cb) != CB_UNKNOWN) return -1;
    int r = factory_callback(cb);
    if (r != CB_UNKNOWN) return r;
    r = options_callback(cb);
    if (r != CB_UNKNOWN) return r;
    r = tune_callback(cb);
    if (r != CB_UNKNOWN) return r;
    if (!strcmp(cb, "RESETRECORDS")) { records_reset(); return -1; }
    r = replay_callback(cb);
    if (r != CB_UNKNOWN) return r;
    r = chronicle_callback(cb);
    if (r != CB_UNKNOWN) return r;
    if (!strncmp(cb, "SHOWCASE.", 9)) { showcase_set(career_showcase_cat(cb + 9)); return 0; }
    /* CARCOMPARE.MERGEDCAR (quick race screens): the selected quick race / owned car */
    if (!strncmp(cb, "CARCOMPARE.", 11)) { showcase_set(g_race.car); return 0; }
    if (!strcmp(cb, "OPTIONS")) { if (strncmp(fe_screen(), "opt_", 4)) fe_goto("opt_audioreal"); return -1; }
    r = career_callback(cb);
    if (r != CB_UNKNOWN) return r;
    if (!strcmp(cb, "SETTYPEQUICKRACE")) { g_race.mode = MODE_QUICK; return 0; }
    if (!strcmp(cb, "SETTYPEKNOCKOUT")) { g_race.mode = MODE_KNOCKOUT; return 0; }
    if (!strcmp(cb, "SETTYPEQUICKKNOCKOUT")) {
        g_race.mode = MODE_QUICKKO;
        if (!fg_trk_circuit(g_race.track)) fg_step("LoopedTrack.Track", 1);
        return 0;
    }
    if (!strcmp(cb, "TRACK1INC")) { fg_step("Track1.Track", 1); return -1; }
    if (!strcmp(cb, "LOOPEDINC")) { fg_step("LoopedTrack.Track", 1); return -1; }
    if (!strcmp(cb, "LOOPEDDEC")) { fg_step("LoopedTrack.Track", -1); return -1; }
    if (!strcmp(cb, "KNOCKOUTTRACKINC")) { g_race.ko_sel = wrap(g_race.ko_sel, 1, g_race.ko_opponents); return -1; }
    if (!strcmp(cb, "KNOCKOUTTRACKDEC")) { g_race.ko_sel = wrap(g_race.ko_sel, -1, g_race.ko_opponents); return -1; }
    if (!strcmp(cb, "MAKERANDOMKNOCKOUT")) {   /* a random list of races on the available tracks */
        for (int k = 0; k < 8; k++) {
            KoRound *r = &g_race.ko[k];
            r->track = s_qtrk[rnd(s_nqtrk)];
            r->direction = 0;
            r->traffic = 0;
            r->laps = 1 + rnd(3);
        }
        return -1;
    }
    if (!strcmp(cb, "TRACK1DEC")) { fg_step("Track1.Track", -1); return -1; }
    if (!strcmp(cb, "GOBACK")) return 0;
    if (!strcmp(cb, "GOBACKMINUSONE")) { fe_back(2); return -1; }
    if (!strcmp(cb, "PLAYGAME")) return FE_RACE;
    if (!strcmp(cb, "CHEATALLCARS")) { s_all_cars = 1; build_lists(); return -1; }
    return 0;
}

static int s_room_active;
int g_room_row[2] = {-1, 0};   /* dealer row position / list size of the last drawn room (autotest log) */

/* the car a 3D car control shows (catalogue index, -1 none) and its paint */
static int s_hint_pcode = -1, s_hint_int;
void fg_car3d_hint(int pcode, int interior) { s_hint_pcode = pcode; s_hint_int = interior; }
static int car3d_cat_of(const FeCtl *c, uint32_t *paint);
static int car3d_cat(const FeCtl *c, uint32_t *paint) {   /* + its livery for car3d (fg_livery) */
    s_hint_pcode = -1;
    s_hint_int = 0;
    int cat = car3d_cat_of(c, paint);
    if (cat >= 0) {
        uint32_t col[4];
        int pkg;
        fg_livery(cat, *paint, s_hint_pcode, s_hint_int, col, &pkg);
        car3d_livery(col, pkg);
        car3d_decal(fg_race_number(s_hint_int));
    }
    return cat;
}
static int car3d_cat_of(const FeCtl *c, uint32_t *paint) {
    *paint = 0;
    int cat = factory_car3d_cat(c->acc, paint);
    if (cat == -2) { cat = compare_car3d_cat(c->acc); if (cat >= 0) *paint = fg_car_colour_rgb(cat, 0); }
    if (cat == -2) cat = career_car3d_cat(c->acc, paint);
    if (cat == -2) { cat = g_race.car; *paint = fg_car_colour_rgb(g_race.car, g_race.colour); }
    return cat;
}

/* the 3D room of the layout (header room=ID_*, FEData/Models) with the screen's 3D car in it; drawn before
   the layout's background. Returns 1 if a room was drawn. */
int fg_draw_room(const char *room, const FeCtl *ctl, int n) {
    static const char *ids[][2] = {{"ID_GARAGE", "garage"}, {"ID_DEALER", "dealer"}, {"ID_FACTORY", "factory"},
                                   {"ID_TRACK", "track"}, {"ID_VICTORY", "victory"}};
    static int frame;
    const char *name = NULL;
    for (int i = 0; i < 5; i++) if (!strcmp(room, ids[i][0])) name = ids[i][1];
    s_room_active = 0;
    if (!name) return 0;
    int cat = -1;
    uint32_t paint = 0;
    for (int i = 0; i < n && cat < 0; i++)
        if (ctl[i].type == CT_CAR3D) cat = car3d_cat(&ctl[i], &paint);
    frame++;
    g_room_film = NULL;
    if (!strcmp(name, "victory") && !g_fe_no_movies) {   /* the era film on the room's screen (0x4fec04..0x4fec8e) */
        static const char *const era_film[3] = {"er2pc-av", "er3pc-av", "er4pc-av"};
        int k = career_era_index() - 1;
        const char *nm = era_film[k >= 0 && k < 3 ? k : 0];
        if (strcasecmp(movie_name(), nm)) movie_open(nm, 0, 1);
        movie_update();
        g_room_film = movie_frame();
    }
    if (!strcmp(name, "track")) {   /* a track change turns the room to the next wall */
        static int last = -1;
        int cur = g_race.track, nt = 0;
        while (fg_trk(nt)) nt++;
        if (last >= 0 && cur != last) {
            int d = cur - last;
            if (nt > 2 && (d > nt / 2 || d < -nt / 2)) d = d > 0 ? -1 : 1;   /* wrapped around the list */
            car3d_room_turn(d);
        }
        last = cur;
    }
    if (!strcmp(name, "dealer")) {   /* the showroom row: the dealer list position of the shown car */
        int idx, cnt;
        for (int i = 0; i < n; i++)
            if (ctl[i].type == CT_CAR3D && career_dealer_row(ctl[i].acc, &idx, &cnt)) {
                car3d_room_row(idx, cnt);
                g_room_row[0] = idx; g_room_row[1] = cnt;
                break;
            }
    }
    s_room_active = car3d_room(s_base, name, cat >= 0 ? fg_car_model(cat) : NULL, cat >= 0 ? fg_car_style(cat) : 0,
                               paint, fg_trk_name(g_race.track), frame / 60.0f);
    return s_room_active;
}

void fg_draw_movie(const FeCtl *c) {   /* film box / circle: the source picks the film as FEMovieBox 0x4cd190 */
    static int demo_k, cur_audio = -1;
    static const char *const demo[5] = {"ch6", "er1pc-av", "er2pc-av", "er3pc-av", "er4pc-av"};   /* ch6 opens on F. Porsche's eyes (user's PC shot) */
    static const char *const chron[5] = {"ch5", "ch3", "ch1", "ch2", "ch4"};   /* 0x507390 by RACEMODEL */
    const char *src = !strncmp(c->acc, "Movie(", 6) ? c->acc + 6 : "";
    const char *nm = NULL;
    int loop = 0, demo_src = 0;
    if (!strncmp(src, "demoloop", 8)) { nm = demo[demo_k % 5]; demo_src = 1; }
    else if (!strncmp(src, "chroniclemain", 13)) {
        int f = chronicle_family();
        nm = chron[f >= 0 && f < 5 ? f : 0];
        loop = !c->ex[0];
    } else if (!strncmp(src, "chronicle", 9)) nm = NULL;   /* per-item films (0x699c98): not in the game data */
    else nm = "er1pc-av";                                     /* careerfirst, tournament and others */
    if (nm && !g_fe_no_movies) {
        if (strcasecmp(movie_name(), nm) || cur_audio != c->ex[0]) {
            movie_open(nm, c->ex[0], loop);
            cur_audio = c->ex[0];
        }
        if (!movie_update() && demo_src) { demo_k++; cur_audio = -1; }
        if (c->ex[1]) movie_draw_oval(c->x, c->y, c->w, c->h, c->ex[2] ? (uint32_t)c->ex[2] << 24 | 0xFFFFFF : 0xFFFFFFFF);
        else movie_draw(c->x, c->y, c->w, c->h);
    }
}

void fg_draw_ctl(const FeCtl *c, int focused) {
    (void)focused;
    char buf[96];
    switch (c->type) {
    case CT_MOVIE:   /* the film in its place of the layout order, then (credits) the scrolling text */
        fg_draw_movie(c);
        if (!strcmp(fe_screen(), "credits")) credits_draw(c);
        break;

    case CT_CAR3D: {   /* the selected car turning in its paint (car3d.c); in a room it stands in the room */
        if (s_room_active) break;
        uint32_t paint = 0;
        int cat = car3d_cat(c, &paint);
        if (cat >= 0) {
            static int frame;
            car3d_draw(s_base, fg_car_model(cat), fg_car_style(cat), paint, c->x, c->y, c->w, c->h,
                       (frame++ % 720) * (3.14159265f / 360.0f));
        }
        break;
    }
    case CT_CARLOGO: {   /* the model's script logo (0x4c1949 / 0x4c1b70): FEData/Art/Finallogos<n>, pair +0x1f6 */
        if (!c->acc[0]) break;
        uint32_t paint;
        const uint8_t *r = fg_car(car3d_cat_of(c, &paint));
        if (!r || strncasecmp((const char *)r + 0x147, "finallogos", 10)) break;
        int f = r[0x147 + 10] == '2', i = *(const int16_t *)(r + 0x1f6);
        static FeImg logo[2][32];
        static uint8_t tried[2][32];
        if (i < 0 || i >= 32) break;
        if (!tried[f][i]) {
            char rel[32];
            snprintf(rel, sizeof(rel), "logo/%d_%d.img", f + 1, i);
            fe_img_load(&logo[f][i], rel);
            tried[f][i] = 1;
        }
        const FeImg *im = &logo[f][i];
        if (!im->px) break;
        int x = c->align == 1 ? c->x - im->w / 2 : c->align == 2 ? c->x - im->w : c->x;
        fe_img_draw(im, x, c->y + (c->h - im->h) / 2, im->w, im->h, 0xFFFFFFFF);
        break;
    }
    case CT_COLORBOX:
        if (fg_text(c->acc, buf, sizeof(buf))) {
            uint32_t col;
            if (!career_colour(c->acc, &col)) col = fg_car_colour_rgb(g_race.car, g_race.colour);
            fe_rect(c->x + c->w - 22, c->y + 2, 18, c->h - 4, 0xFF000000 | col);
        }
        break;
    default:
        if (factory_draw_ctl(c)) break;
        if (showcase_draw_ctl(c)) break;
        if (options_draw_ctl(c, focused)) break;
        if (chronicle_draw_ctl(c, focused)) break;
        career_draw_ctl(c, focused);
        break;
    }
}

/* knockout race info: the next race and who is still in */
void fg_draw_screen(const char *screen) {
    career_draw_screen(screen);
    if (strcmp(screen, "knockoutraceinfo") || !g_ko.active) return;
    char b[96];
    const KoRound *kr = &g_race.ko[g_ko.round];
    snprintf(b, sizeof(b), "%d / %d", g_ko.round + 1, g_ko.n - 1);
    fe_text(2, 24, 40, b, 0xFF00BBFF, 0);
    snprintf(b, sizeof(b), "%s", fe_str(fg_trk_title(kr->track)));
    fe_text(2, 90, 40, b, 0xFFFFFFFF, 0);
    snprintf(b, sizeof(b), "%s  %s  %s", fe_str(410 + kr->direction), fe_str(403 - kr->traffic),
             fe_str(fg_trk_circuit(kr->track) ? 419 + kr->laps : 420));
    fe_text(4, 90, 58, b, 0xFFC0C0C0, 0);
    int y = 84;
    for (int i = 0; i < g_ko.n; i++) {
        uint32_t c = g_ko.out[i] ? 0xFF606060 : i == 0 ? 0xFF00BBFF : 0xFFFFFFFF;
        fe_text(5, 24, y, i == 0 ? "Player" : fe_str(g_ko.name_sid[i]), c, 0);
        fe_text(4, 110, y + 1, fg_car_name(g_ko.cat[i]), c, 0);
        if (g_ko.out[i]) { snprintf(b, sizeof(b), "%s %d", fe_str(100000 + 18169), g_ko.out[i]); fe_text(5, 330, y, b, c, 0); }
        else if (g_ko.last_place[i]) { snprintf(b, sizeof(b), "%s", fe_str(100000 + 18116 + g_ko.last_place[i] - 1)); fe_text(5, 330, y, b, c, 0); }
        y += 16;
    }
}

/* opponent cars for a quick race (0x4f4fa0): mode 0 the player's car, 1 same era (+0x1b0), 2 same class (+0x1ac),
   3 both, 4 any car of the opponent list; each with a random paint option */
static uint32_t s_rnd = 12345;
static int rnd(int n) { s_rnd = s_rnd * 1103515245u + 12345u; return n > 0 ? (int)((s_rnd >> 16) % (uint32_t)n) : 0; }
void fg_pick_opponents(int n, int *cars, int *paints) {
    const uint8_t *me = fg_car(g_race.car);
    int32_t era = s32(me + 0x1b0), cls = s32(me + 0x1ac);
    for (int k = 0; k < n; k++) {
        int pool[160], np = 0;
        for (int j = 0; j < s_nocar; j++) {
            const uint8_t *r = fg_car(s_ocar[j]);
            int ok = g_race.opp_mode == 4 || (g_race.opp_mode == 1 && s32(r + 0x1b0) == era) ||
                     (g_race.opp_mode == 2 && s32(r + 0x1ac) == cls) ||
                     (g_race.opp_mode == 3 && s32(r + 0x1b0) == era && s32(r + 0x1ac) == cls);
            if (ok) pool[np++] = s_ocar[j];
        }
        cars[k] = g_race.opp_mode == 0 || !np ? g_race.car : pool[rnd(np)];
        paints[k] = rnd(fg_car_colours(cars[k]));
    }
}
void fg_seed(uint32_t s) { s_rnd = s; }
