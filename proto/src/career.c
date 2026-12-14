/* Career side of the front end: player profiles, track records and Evolution (tournaments, money, garage, dealer,
 * used cars, repair, paint shop). Factory Driver follows (see CONTENT_PLAN.md).
 *
 * Original rules used here (Porsche.exe, addresses in brackets):
 * - nfs5.trn records (0xd40 bytes): +0 id, +4 list (0x209..0x20b era events, 0x20c..0x20e club events), +8 year,
 *   +0x24 title, +0x28 description, +0x2c car restriction text, +0x30 allowed car ids (u16 x 24), +0xdc entry fee,
 *   +0xe4 type (2 = end-of-era bonus race), +0xe6 difficulty, +0xec prize money by final standing (8 x i32),
 *   +0x114 opponents, entries from +0x118 (0x58 bytes: driver id, car id, part count + ids, +0x34 paint entry, +0x44 interior),
 *   +0x39c races, 0xa4 bytes each from +0x3a0 (track id, laps, reverse, +8 prize by place 8 x i32,
 *   +0x28 bonus, +0x2c bonus threshold), +0xd3c times completed.
 * - Tournament end [0x503ad0]: club events can be repeated; an era event counts when the player's standing is
 *   1..3 [0x503660]; its first completion moves the year along the table at 0x5b8670; when every era event
 *   (except the bonus race) is completed the era advances 0x209 -> 0x20a -> 0x20b, after 0x20b the career is
 *   done. The next event is the first uncompleted era event in file order.
 * - Standings [0x503660]: points per race (the win is worth 8 [0x504370]), then winnings.
 * - A car is a set of part instances from nfs5.prt (360 bytes: +0 id, +4 name, +8 model, +0x26 category,
 *   +0x28 category name, +0x46 year, +0x5c price); damage per category is the mean of its parts
 *   [0x4ef580]; bodywork = (category 6 + 7) / 2 [0x4ef7d0]; overall = sum / 9 [0x4ef960].
 * - Repair cost of a part [0x518880] = price x (1 + inflation since the part's year / 100) x damage / 100 with
 *   the yearly inflation table at 0x5ba4a4.
 * - Car record: +0 id, +0x1f8 first year, +0x202 last year, +0x208 price, +0x20c value curve (% of the price per
 *   year from 1950), +0x3bc stock parts (u16 count + ids), +0x528 interior colours; start cash 11,000.
 * Rules not yet traced in the exe are marked "approx". */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stddef.h>
#include <pspiofilemgr.h>
#include "fe.h"
#include "fe_game.h"

#define TRN_REC 0xd40
#define PRT_REC 360
#define MAX_OWNED 12
#define MAX_PARTS 20   /* the car's part slots (+0x768) */
#define MAX_USED 8
#define HUD(id) fe_str(100000 + (id))

static char s_base[256];
static uint8_t *s_trn, *s_prt, *s_per;
static int s_ntrn, s_nprt, s_nper;

static int16_t rd16(const uint8_t *p) { int16_t v; memcpy(&v, p, 2); return v; }
static int32_t rd32(const uint8_t *p) { int32_t v; memcpy(&v, p, 4); return v; }
static float f32(const uint8_t *p) { float v; memcpy(&v, p, 4); return v; }

static void *load_fe(const char *rel, int *n) {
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

/* ------------------------------------------------------------------ catalogue helpers */
static const uint8_t *trn(int i) { return i >= 0 && i < s_ntrn ? s_trn + i * TRN_REC : NULL; }
static const uint8_t *prt(int i) { return i >= 0 && i < s_nprt ? s_prt + i * PRT_REC : NULL; }
static int prt_by_id(int id) {
    for (int i = 0; i < s_nprt; i++) if (rd32(s_prt + i * PRT_REC) == id) return i;
    return -1;
}
static int car_by_id(int id) {
    for (int i = 0; i < fg_ncars(); i++) if (rd16(fg_car(i)) == id) return i;
    return -1;
}
static int trk_by_id(int id) {
    for (int i = 0; i < fg_ntrks(); i++) if (rd16(fg_trk(i)) == id) return i;
    return -1;
}
/* nfs5.per driver id -> record index (the physics' driver table has the same order) */
static int driver_by_id(int id) {
    for (int i = 0; i < s_nper; i++) if (rd32(s_per + i * 0x2c) == id) return i;
    return -1;
}
int career_car_by_id(int id) { return car_by_id(id); }
int career_trk_by_id(int id) { return trk_by_id(id); }
int career_driver_by_id(int id) { return driver_by_id(id); }
const uint8_t *career_part_by_id(int id) { return prt(prt_by_id(id)); }
int career_driver_sid(int idx) { return idx >= 0 && idx < s_nper ? rd16(s_per + idx * 0x2c + 4) : 0; }

static int trn_list(int t) { return trn(t) ? rd32(trn(t) + 4) : 0; }
static int trn_type(int t) { return trn(t) ? rd16(trn(t) + 0xe4) : 0; }
static int trn_nraces(int t) { int n = trn(t) ? rd16(trn(t) + 0x39c) : 0; return n < 0 ? 0 : n > 10 ? 10 : n; }
static const uint8_t *trn_race(int t, int k) { return trn(t) + 0x3a0 + k * 0xa4; }
static int trn_nopp(int t) { int n = trn(t) ? rd32(trn(t) + 0x114) : 0; return n < 0 ? 0 : n > 7 ? 7 : n; }
static const uint8_t *trn_opp(int t, int k) { return trn(t) + 0x118 + k * 0x58; }

/* yearly price inflation in percent [0x5ba4a4], from 1950 */
static const int8_t INFLATION[62] = {1, 2, 2, 2, 2, 3, 4, 5, 4, 5, 6, 7, 8, 12, 4, 5, 4, 2, 3, 2, 3, 4, 3, 5, 6, 7, 2,
    4, 5, 8, 9, 2, 5, 4, 6, 3, 7, 4, 7, 6, 6, 4, 7, 3, 6, 8, 3, 4, 5, 2, 4, 3, 4, 2, 5, 2, 1, 3, 7, 5, 4, 3};
/* the year after each first completion of an era event [0x5b8670] */
static const int YEARS[17] = {1950, 1956, 1960, 1965, 1969, 1970, 1973, 1975, 1978, 1982, 1988, 1989, 1993, 1996,
    1997, 1999, 2000};
static int inflation(int from, int to) {   /* percent from year index `from` to `to` (years since 1950) */
    int s = 0;
    for (int k = 0; k < to - from && k < 62; k++) s += INFLATION[k];
    return s;
}

/* ------------------------------------------------------------------ profile */
typedef struct { int16_t part; int16_t pad; float damage; } PartInst;   /* damage 0..100 (+0x164) */
typedef struct {
    int cat, paint, interior, price, km;
    int nparts;
    PartInst part[MAX_PARTS];
    float zone[10];      /* the original model's damage zones, carried between races */
} OwnedCar;
/* interior: bits 0..7 = interior colour entry, bits 8..15 = race number + 1 (0 = none; OwnedCar.DecalNum, the
   original's car +0x510, -1..99) */
#define INT_IDX(c) ((c)->interior & 0xff)
#define DECAL_NUM(c) ((((c)->interior >> 8) & 0xff) - 1)
typedef struct {
    int done;
    int16_t pts[8];
    int32_t money[8];
} RaceState;
typedef struct {
    char magic[4];
    int version;
    char name[16];
    int cash, year, era, career_done, bonus_era;   /* bonus_era: list whose bonus race is open, 0 = none */
    int nowned, sel;
    OwnedCar car[MAX_OWNED];
    int16_t completed[40];
    int cur, cur_car;    /* tournament in progress (record index, -1 none) and the owned car entered (-1 lent) */
    RaceState race[10];
    int nused;
    OwnedCar used[MAX_USED];
    int used_year;
    int records[16][4];
    /* v3: Factory Driver progress (nfs5.fac +0xe8 per mission, flags: 1 welcome shown, 2 first licence shown,
       4 .. end-of-level texts shown per level 1..3 (bit 2 + level)) */
    int16_t fac_done[40];
    int fac_flags;
    /* v4: car setup per owned car (tune.c order) as the FE car record +0x6d0, and the SAVESETTINGS copy (+0x714) */
    float tune[MAX_OWNED][2 * TUNE_N];
    /* v5: the player's picture (ALLdrivr.fsh shape: 0..3 male, 4..7 female, 8 none = helmet; the original keeps
       it as the first character of the user list entry, 0x4cfb70) */
    int picture;
} Profile;

static Profile P;
static int s_have_profile;
static char s_names[8][16];
static int s_nnames, s_name_sel;
static int s_pics[8];          /* the picture of each listed profile */
static int s_pick = 8;         /* createplayer's driver choice (0x5d8f2c, 8 = none yet) */
static char s_input[16];
static int s_cursor;

static void save_path(char *o, int n, const char *name) { snprintf(o, n, "%ssave/%s.sav", s_base, name); }

static void profiles_scan(void) {
    s_nnames = 0;
    char p[320];
    snprintf(p, sizeof(p), "%ssave", s_base);
    SceUID d = sceIoDopen(p);
    if (d < 0) return;
    SceIoDirent e;
    memset(&e, 0, sizeof(e));
    while (sceIoDread(d, &e) > 0 && s_nnames < 8) {
        int l = strlen(e.d_name);
        if (l > 4 && l < 20 && !strcmp(e.d_name + l - 4, ".sav")) {
            memcpy(s_names[s_nnames], e.d_name, l - 4);
            s_names[s_nnames][l - 4] = 0;
            /* the picture field of v5 profiles (older ones: none) */
            char fp[320];
            int pic = 8, ver = 0;
            snprintf(fp, sizeof(fp), "%s/%s", p, e.d_name);
            FILE *f = fopen(fp, "rb");
            if (f) {
                if (fseek(f, 4, SEEK_SET) == 0 && fread(&ver, 4, 1, f) == 1 && ver >= 5 &&
                    fseek(f, (long)offsetof(Profile, picture), SEEK_SET) == 0 && fread(&pic, 4, 1, f) == 1 && (pic < 0 || pic > 8))
                    pic = 8;
                fclose(f);
            }
            s_pics[s_nnames] = pic;
            s_nnames++;
        }
        memset(&e, 0, sizeof(e));
    }
    sceIoDclose(d);
    if (s_name_sel >= s_nnames) s_name_sel = 0;
}

static void profile_save(void) {
    if (!s_have_profile) return;
    char p[320];
    snprintf(p, sizeof(p), "%ssave", s_base);
    sceIoMkdir(p, 0777);
    save_path(p, sizeof(p), P.name);
    FILE *f = fopen(p, "wb");
    if (!f) return;
    fwrite(&P, sizeof(P), 1, f);
    fclose(f);
}

static void profile_new(const char *name) {
    memset(&P, 0, sizeof(P));
    memcpy(P.magic, "NF5S", 4);
    P.version = 5;
    strncpy(P.name, name, sizeof(P.name) - 1);
    P.picture = s_pick;
    P.cash = 11000;           /* PlayerInfo default */
    P.year = YEARS[0];
    P.era = 0x209;
    P.cur = -1;
    P.cur_car = -1;
    P.used_year = -1;
    s_have_profile = 1;
}

static int profile_load(const char *name) {
    char p[320];
    save_path(p, sizeof(p), name);
    FILE *f = fopen(p, "rb");
    if (!f) return -1;
    static Profile t;
    memset(&t, 0, sizeof(t));
    int got = fread(&t, 1, sizeof(t), f);
    int v4 = (int)offsetof(Profile, picture), v3 = v4 - (int)sizeof(t.tune), v2 = v3 - (int)(sizeof(t.fac_done) + sizeof(t.fac_flags));
    int ok = !memcmp(t.magic, "NF5S", 4) && ((t.version == 5 && got == (int)sizeof(t)) || (t.version == 4 && got >= v4) ||
                                            (t.version == 3 && got >= v3) || (t.version == 2 && got >= v2));
    if (ok && t.version == 2) { memset(t.fac_done, 0, sizeof(t.fac_done)); t.fac_flags = 0; t.version = 3; }
    if (ok && t.version == 3) {
        for (int i = 0; i < MAX_OWNED; i++) { tune_default(t.tune[i]); tune_default(t.tune[i] + TUNE_N); }
        t.version = 4;
    }
    if (ok && t.version == 4) { t.picture = 8; t.version = 5; }
    if (t.picture < 0 || t.picture > 8) t.picture = 8;
    fclose(f);
    if (!ok) return -2;
    P = t;
    s_have_profile = 1;
    return 0;
}

/* Factory Driver progress in the profile (factory.c); NULL without a profile */
int16_t *career_fac_done(void) { return s_have_profile ? P.fac_done : NULL; }
int *career_fac_flags(void) { return s_have_profile ? &P.fac_flags : NULL; }
void career_save(void) { profile_save(); }
float *career_tune(void) { return s_have_profile && P.nowned ? P.tune[P.sel] : NULL; }

int career_has_profile(void) { return s_have_profile; }
void career_pick_profile(void) { profiles_scan(); fe_goto("selectname"); }

/* game start: the player list (selectname: load / new / remove) over the main menu; loading or creating a
   profile returns to the main menu, GOBACK skips it */
static int s_startup;
void career_startup(void) {
    profiles_scan();
    s_startup = 1;
    fe_goto("selectname");
}

const char *career_player_name(void) { return s_have_profile ? P.name : "Player"; }

static const char *money(char *o, int n, int v);

/* ------------------------------------------------------------------ cars and parts */
static int part_value_base(int pi) {   /* price with inflation since the part's year [0x518880] */
    const uint8_t *r = prt(pi);
    if (!r) return 0;
    int price = rd32(r + 0x5c), yr = rd16(r + 0x46);
    return price + price * inflation(yr - 1950, P.year - 1950) / 100;
}
static int part_cat(int pi) { const uint8_t *r = prt(pi); return r ? rd16(r + 0x26) : 0; }

static void car_stock(OwnedCar *c, int cat) {
    memset(c, 0, sizeof(*c));
    c->cat = cat;
    const uint8_t *r = fg_car(cat);
    if (!r) return;
    int n = rd16(r + 0x3bc);
    for (int k = 0; k < n && k < 40 && c->nparts < MAX_PARTS; k++) {
        int pi = prt_by_id(rd16(r + 0x3be + k * 2));
        if (pi >= 0) { c->part[c->nparts].part = pi; c->part[c->nparts].damage = 0; c->nparts++; }
    }
}

/* repair categories: 0 engine 1 brakes 2 transmission 3 suspension 4 shocks 5 sway bars 6 tires 7 bodywork
   8 cosmetic = part categories 1, 2, 3, 4, 5, 8, 9, 6+7, 10 */
static const int REPAIR_CAT[9] = {1, 2, 3, 4, 5, 8, 9, -1, 10};
static float cat_damage(const OwnedCar *c, int pc) {
    float s = 0;
    int n = 0;
    for (int k = 0; k < c->nparts; k++) if (part_cat(c->part[k].part) == pc) { s += c->part[k].damage; n++; }
    return n > 1 ? s / n : s;
}
static float rep_damage(const OwnedCar *c, int r) {
    if (r == 7) return (cat_damage(c, 6) + cat_damage(c, 7)) * 0.5f;
    return cat_damage(c, REPAIR_CAT[r]);
}
static float overall_damage(const OwnedCar *c) {
    float s = 0;
    for (int r = 0; r < 9; r++) s += rep_damage(c, r);
    return s / 9.0f;
}
static int rep_cost(const OwnedCar *c, int r) {
    int s = 0;
    for (int k = 0; k < c->nparts; k++) {
        int pc = part_cat(c->part[k].part);
        int in = r == 7 ? (pc == 6 || pc == 7) : pc == REPAIR_CAT[r];
        if (in) s += part_value_base(c->part[k].part) * c->part[k].damage / 100;
    }
    return s;
}
static int total_cost(const OwnedCar *c) { int s = 0; for (int r = 0; r < 9; r++) s += rep_cost(c, r); return s; }

/* new price this year: catalogue price with inflation since the model's first year */
static int car_new_price(int cat) {
    const uint8_t *r = fg_car(cat);
    int price = rd32(r + 0x208), y0 = rd16(r + 0x1f8);
    return price + price * inflation(y0 - 1950, P.year - 1950) / 100;
}
/* value: catalogue price x the car's value curve for this year [+0x20c], less the repair cost (approx) */
static int car_value(const OwnedCar *c) {
    const uint8_t *r = fg_car(c->cat);
    int idx = P.year - 1950;
    if (idx < 0) idx = 0;
    if (idx > 51) idx = 51;
    float curve = f32(r + 0x20c + idx * 4);
    int v = (int)(rd32(r + 0x208) * curve / 100.0f) - total_cost(c);
    return v < 0 ? 0 : v;
}

/* dealer: cars on sale this year (first year <= year <= last year) */
static int s_dealer[160], s_ndealer, s_dsel, s_dcol, s_dint;
static void dealer_build(void) {
    s_ndealer = 0;
    for (int i = 0; i < fg_ncars() && s_ndealer < 160; i++) {
        const uint8_t *r = fg_car(i);
        if (fg_car_kind(i) != 0 || fg_car_avail(i) == 3) continue;
        if (rd16(r + 0x1f8) <= P.year && P.year <= rd16(r + 0x202) && rd32(r + 0x208) > 0) s_dealer[s_ndealer++] = i;
    }
    if (s_dsel >= s_ndealer) s_dsel = 0;
}

/* used cars (approx): models already built, with wear and mileage, a new offer every year */
static uint32_t s_rnd = 1;
static int rnd(int n) { s_rnd = s_rnd * 1103515245u + 12345u; return n > 0 ? (int)((s_rnd >> 16) % (uint32_t)n) : 0; }
static int s_usel;
static int s_td;   /* test drive requested (career_testdrive_setup) */
static int s_td_prize;   /* the next test drive is the practice run of the prize car (victoryroom) */

/* the bonus race of the era just finished (P.bonus_era) and its prize car */
static int bonus_event(void) {
    for (int i = 0; i < s_ntrn; i++) if (trn_type(i) == 2 && trn_list(i) == P.bonus_era) return i;
    return -1;
}
static int bonus_prize_cat(void) {
    int t = P.bonus_era ? bonus_event() : -1;
    return t >= 0 ? car_by_id(rd16(trn(t) + 0x30)) : -1;
}
/* used car market (UsedCarMarket, 0x4f7db0 per year): 0x4f80c0 offers every catalogue model at least two years
   old (first year +0x1f8 < year - 1, +0x204 not 2/3) when AGE_TAB[age] <= rand % 60, appending in catalogue order
   and dropping the oldest offer past 24 (here past MAX_USED: the newest offers stay, as in the original). A used
   car (0x4f82c0): random colour entry (body + its stripe colours) and interior, a random stripe package with 49 %,
   mileage and age from banded tables (0x5b7b48 / 0x5b7bc8), a share of the compatible parts fitted (0x4f8590,
   bands 0x5b7b08), price 0x4f8e50: value + mileage and condition percentages (0x5b7c08 / 0x5b7c48) + the parts'
   value over the stock parts' + age x value / 100, at least 5 % of the value; a race number with 19 %. Not ported:
   the yearly sales between offers (0x4f7e90), the part wear (approx: from the mileage). */
static int part_installed(const OwnedCar *c, int pi);
static int part_slot_like(const OwnedCar *c, int pi);
static int npackages(void);
static int interior_count(int cat);
static const int AGE_TAB[61] = {5, 10, 15, 20, 25, 35, 50, 70, 80, 80, 70, 50, 40, 30, 20, 10, 5, 5, 5, 5, 5, 5, 5,
                                5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5,
                                5, 5, 4, 4, 4, 3, 3, 3, 2, 2};
static int band_pick(const int (*t)[4], int n) {   /* {lo, hi, min, max}: rand % 100 in lo..hi -> min + rand % (max - min) */
    int r = rnd(100), v = 0;
    for (int i = 0; i < n; i++)
        if (t[i][0] <= r && r <= t[i][1]) v = t[i][2] + (t[i][3] > t[i][2] ? rnd(t[i][3] - t[i][2]) : 0);
    return v;
}
static int s_used_age[MAX_USED];   /* 0x69c of the offers (price) */
static int used_price(const OwnedCar *c, int age) {
    static const int KM[5][3] = {{0, 5000, 0}, {5001, 10000, -10}, {10001, 15000, -15}, {15001, 20000, -25},
                                 {20001, 1000000, -30}};
    static const int COND[5][3] = {{0, 5, -1}, {6, 10, -6}, {11, 15, -11}, {16, 25, -16}, {26, 100, -26}};
    const uint8_t *r = fg_car(c->cat);
    int idx = P.year - 1950;
    idx = idx < 0 ? 0 : idx > 51 ? 51 : idx;
    int v = (int)(rd32(r + 0x208) * f32(r + 0x20c + idx * 4) / 100.0f), km = 0, cond = 0;
    for (int i = 0; i < 5; i++) if (KM[i][0] <= c->km && c->km <= KM[i][1]) km = KM[i][2] * v / 100;
    int d = (int)overall_damage(c);
    for (int i = 0; i < 5; i++) if (COND[i][0] <= d && d <= COND[i][1]) cond = COND[i][2] * v / 100;
    int parts = 0;
    OwnedCar st;
    car_stock(&st, c->cat);
    for (int k = 0; k < c->nparts; k++) parts += part_value_base(c->part[k].part);
    for (int k = 0; k < st.nparts; k++) parts -= part_value_base(st.part[k].part);
    int p = parts + age * v / 100 + cond + km + v;
    return p < v / 20 ? v / 20 : p;
}
static void used_fit_parts(OwnedCar *c) {   /* 0x4f8590: a banded share of the compatible parts */
    static const int PCT[4][4] = {{0, 5, 0, 0}, {6, 45, 1, 10}, {46, 75, 11, 20}, {76, 100, 21, 50}};
    const uint8_t *r = fg_car(c->cat);
    int list[40], nl = 0, n = rd16(r + 0x32e);
    for (int k = 0; k < n && k < 40; k++) {
        int pi = prt_by_id(rd16(r + 0x330 + k * 2));
        if (pi >= 0 && rd16(prt(pi) + 0x46) <= P.year) list[nl++] = pi;
    }
    int fit = band_pick(PCT, 4) * nl / 100;
    for (int f = 0; f < fit && nl; f++) {
        int pi = list[rnd(nl)];
        if (part_installed(c, pi)) continue;
        int k = part_slot_like(c, pi);
        if (k < 0) {
            if (c->nparts >= MAX_PARTS) continue;
            k = c->nparts++;
        }
        c->part[k].part = (int16_t)pi;
    }
}
static void used_build(void) {
    static const int KMB[4][4] = {{0, 5, 0, 0}, {6, 20, 2000, 15000}, {21, 80, 15000, 25000}, {81, 100, 25000, 100000}};
    static const int AGEB[4][4] = {{0, 5, 0, 0}, {6, 20, 1, 2}, {21, 80, 3, 10}, {81, 100, 11, 50}};
    if (P.used_year == P.year) return;
    P.used_year = P.year;
    s_rnd = P.year * 7919u + 17;
    P.nused = 0;
    for (int i = 0; i < fg_ncars(); i++) {
        const uint8_t *r = fg_car(i);
        int y0 = rd16(r + 0x1f8), av = fg_car_avail(i), age = P.year - y0;
        if (fg_car_kind(i) != 0 || av == 2 || av == 3 || rd32(r + 0x208) <= 0 || y0 >= P.year - 1) continue;
        if (AGE_TAB[age > 60 ? 60 : age] > rnd(60)) continue;
        if (P.nused == MAX_USED) {   /* drop the oldest offer */
            memmove(&P.used[0], &P.used[1], sizeof(P.used[0]) * (MAX_USED - 1));
            memmove(&s_used_age[0], &s_used_age[1], sizeof(s_used_age[0]) * (MAX_USED - 1));
            P.nused--;
        }
        OwnedCar *c = &P.used[P.nused];
        car_stock(c, i);
        int k = rnd(fg_car_colours(i)), npk = npackages();
        c->paint = k | (k + 1) << 8 | (k + 1) << 16;
        if (rnd(100) > 50 && npk > 1) c->paint |= rnd(npk) << 24;
        c->interior = rnd(interior_count(i));
        if (rnd(100) > 80) c->interior |= (rnd(100) - 1 + 1) << 8;   /* a race number with 19 % (-1..98) */
        c->km = band_pick(KMB, 4);
        s_used_age[P.nused] = band_pick(AGEB, 4);
        used_fit_parts(c);
        /* part wear (not traced): grows with the mileage */
        for (int q = 0; q < c->nparts; q++) c->part[q].damage = (float)(c->km / 2500 + rnd(1 + c->km / 2500));
        P.nused++;
    }
    for (int k = 0; k < P.nused; k++) P.used[k].price = used_price(&P.used[k], s_used_age[k]);
    if (s_usel >= P.nused) s_usel = 0;
}

static int add_car(const OwnedCar *c) {
    if (P.nowned >= MAX_OWNED) return -1;
    P.car[P.nowned] = *c;
    tune_default(P.tune[P.nowned]);
    tune_default(P.tune[P.nowned] + TUNE_N);
    P.sel = P.nowned++;
    return 0;
}

/* a prize car (Factory Driver) into the garage: stock parts, no price; 0 = ok */
int career_give_car(int cat) {
    if (!s_have_profile || cat < 0) return -1;
    OwnedCar c;
    car_stock(&c, cat);
    if (add_car(&c)) return -1;
    profile_save();
    return 0;
}

/* ------------------------------------------------------------------ parts shop */
/* compatible parts of a car: u16 count at +0x32e, ids from +0x330; on sale from their year (+0x46); an installed
   part is replaced by a bought one with the same name (+0x28), selling puts the stock part back (approx) */
static int s_plist[64], s_npl, s_psel;
static int s_shop[16], s_nshop, s_ssel;
static int part_installed(const OwnedCar *c, int pi) {
    for (int k = 0; k < c->nparts; k++) if (c->part[k].part == pi) return 1;
    return 0;
}
static int part_slot_like(const OwnedCar *c, int pi) {   /* the installed part this one would replace */
    const uint8_t *r = prt(pi);
    for (int k = 0; k < c->nparts; k++) {
        const uint8_t *q = prt(c->part[k].part);
        if (q && rd16(q + 0x26) == rd16(r + 0x26) && !strcmp((const char *)q + 0x28, (const char *)r + 0x28)) return k;
    }
    return -1;
}
static void parts_build(void) {
    s_npl = 0;
    if (!P.nowned) return;
    const OwnedCar *c = &P.car[P.sel];
    const uint8_t *r = fg_car(c->cat);
    int n = rd16(r + 0x32e);
    for (int k = 0; k < n && k < 40 && s_npl < 64; k++) {
        int pi = prt_by_id(rd16(r + 0x330 + k * 2));
        if (pi < 0 || part_installed(c, pi) || rd16(prt(pi) + 0x46) > P.year || rd32(prt(pi) + 0x5c) <= 0) continue;
        s_plist[s_npl++] = pi;
    }
    if (s_psel >= s_npl) s_psel = 0;
}
static int shop_total(void) { int s = 0; for (int i = 0; i < s_nshop; i++) s += part_value_base(s_shop[i]); return s; }
static void part_label(int pi, char *o, int n) {
    const uint8_t *r = prt(pi);
    char m[24];
    snprintf(o, n, "%s\t%s", fe_str(rd32(r + 4)), money(m, sizeof(m), part_value_base(pi)));   /* name, COST column */
}

/* ------------------------------------------------------------------ advanced repair (advancedrepair.lay)
   The selected owned car's damaged parts; FIX PART quotes the repair (part value x damage, as QUICKFIX),
   REPLACE PART a new part (its full value); ACCEPT pays the quote and applies it (approx: the original's
   per-part rules were not traced). */
typedef struct { int k, replace; } RepairItem;
static int s_rdl[MAX_PARTS], s_nrdl, s_rdsel;          /* damaged parts: indices into the car's parts */
static RepairItem s_rq[MAX_PARTS];
static int s_nrq, s_rqsel, s_rq_car = -1;

static void repair_build(void) {
    s_nrdl = 0;
    if (!P.nowned) { s_nrq = 0; return; }
    if (s_rq_car != P.sel) { s_nrq = s_rqsel = 0; s_rq_car = P.sel; }
    const OwnedCar *c = &P.car[P.sel];
    for (int k = 0; k < c->nparts; k++) if (c->part[k].damage >= 0.5f) s_rdl[s_nrdl++] = k;
    if (s_rdsel >= s_nrdl) s_rdsel = s_nrdl ? s_nrdl - 1 : 0;
    if (s_rqsel >= s_nrq) s_rqsel = s_nrq ? s_nrq - 1 : 0;
}
static int repair_item_cost(const RepairItem *q) {
    const PartInst *pt = &P.car[P.sel].part[q->k];
    int v = part_value_base(pt->part);
    return q->replace ? v : (int)(v * pt->damage / 100.0f);
}
static int repair_total(void) { int t = 0; for (int i = 0; i < s_nrq; i++) t += repair_item_cost(&s_rq[i]); return t; }

static int repair_callback(const char *cb) {
    char msg[96], m[24];
    if (strcmp(fe_screen(), "advancedrepair")) return CB_UNKNOWN;
    repair_build();
    if (!strcmp(cb, "fixpart") || !strcmp(cb, "replacepart")) {
        if (!s_nrdl) return -1;
        int k = s_rdl[s_rdsel], rep = cb[0] == 'r';
        for (int i = 0; i < s_nrq; i++) if (s_rq[i].k == k) { s_rq[i].replace = rep; s_rqsel = i; return -1; }
        if (s_nrq < MAX_PARTS) { s_rq[s_nrq].k = k; s_rq[s_nrq].replace = rep; s_rqsel = s_nrq++; }
        return -1;
    }
    if (!strcmp(cb, "removeitem")) {
        if (s_nrq) { memmove(s_rq + s_rqsel, s_rq + s_rqsel + 1, (s_nrq - s_rqsel - 1) * sizeof(RepairItem)); s_nrq--; }
        if (s_rqsel >= s_nrq && s_rqsel) s_rqsel--;
        return -1;
    }
    if (!strcmp(cb, "clearlist")) { s_nrq = s_rqsel = 0; return -1; }
    if (!strcmp(cb, "acceptlist")) {
        if (!s_nrq) return -1;
        int cost = repair_total();
        if (cost > P.cash) { fe_message("You cannot afford the repairs."); return -1; }
        OwnedCar *c = &P.car[P.sel];
        float body0 = rep_damage(c, 7);
        for (int i = 0; i < s_nrq; i++) c->part[s_rq[i].k].damage = 0;
        /* the race damage zones follow the bodywork */
        float body1 = rep_damage(c, 7), f = body0 > 0 ? body1 / body0 : 0;
        for (int z = 0; z < 10; z++) c->zone[z] *= f;
        P.cash -= cost;
        s_nrq = s_rqsel = 0;
        snprintf(msg, sizeof(msg), "Repaired for %s.", money(m, sizeof(m), cost));
        fe_message(msg);
        profile_save();
        return -1;
    }
    return CB_UNKNOWN;
}

/* ------------------------------------------------------------------ tournaments */
/* era of the career for the loading screen: 1..3 (0x209..0x20b), 0 = none (0x4a4c1a) */
int career_era_index(void) { return P.era >= 0x209 && P.era <= 0x20b ? P.era - 0x209 + 1 : 0; }

static int s_evtype;   /* 0 era events, 1 club events */
static int s_tsel;     /* selected record */
static int s_rsel;     /* prerace: selected remaining race */

static int trn_visible(int t) {
    int l = trn_list(t);
    if (s_evtype) return l == P.era + 3;                 /* the club events of the era */
    if (trn_type(t) == 2) return P.bonus_era == l;       /* the bonus race of the era just finished */
    return l == P.era;
}
static int trn_open(int t) {
    int l = trn_list(t);
    if (!trn_visible(t)) return 0;
    if (l >= 0x20c || trn_type(t) == 2) return 1;
    for (int i = 0; i < t; i++)                          /* era events in order: every earlier one completed */
        if (trn_list(i) == l && trn_type(i) != 2 && !P.completed[i]) return 0;
    return 1;
}
static void tsel_fix(int d) {
    if (d == 0 && trn_visible(s_tsel)) return;
    if (d == 0) d = 1;
    for (int k = 0; k < s_ntrn; k++) {
        s_tsel = ((s_tsel + d) % s_ntrn + s_ntrn) % s_ntrn;
        if (trn_visible(s_tsel)) return;
    }
}
static int car_allowed(int t, int cat) {
    const uint8_t *r = trn(t);
    int id = rd16(fg_car(cat));
    for (int k = 0; k < 24; k++) if (rd16(r + 0x30 + k * 2) == id) return 1;
    return 0;
}

static int standing(int t, int who) {   /* 1-based rank of participant `who` by points, then winnings */
    int n = trn_nopp(t) + 1, pts[8] = {0}, mon[8] = {0};
    for (int k = 0; k < trn_nraces(t); k++)
        if (P.race[k].done) for (int p = 0; p < n; p++) { pts[p] += P.race[k].pts[p]; mon[p] += P.race[k].money[p]; }
    int rank = 1;
    for (int p = 0; p < n; p++)
        if (p != who && (pts[p] > pts[who] || (pts[p] == pts[who] && mon[p] > mon[who]))) rank++;
    return rank;
}

/* ------------------------------------------------------------------ hooks for fe_game.c / main.c */
void career_init(const char *base) {
    strncpy(s_base, base, sizeof(s_base) - 1);
    int n;
    s_trn = load_fe("nfs5.trn", &n); s_ntrn = s_trn ? n / TRN_REC : 0;
    if (s_ntrn > 40) s_ntrn = 40;
    s_prt = load_fe("nfs5.prt", &n); s_nprt = s_prt ? n / PRT_REC : 0;
    s_per = load_fe("nfs5.per", &n); s_nper = s_per ? n / 0x2c : 0;
    profiles_scan();
    memset(&P, 0, sizeof(P));
    P.cur = -1;
}

int fg_car_owned(int car) {
    if (!s_have_profile) return 0;
    for (int i = 0; i < P.nowned; i++) if (P.car[i].cat == car) return 1;
    return 0;
}
/* tracks: unlocked by the career's completed tournaments (approx) */
int fg_trk_unlocked(int trk) {
    if (!s_have_profile || !fg_trk(trk)) return 0;
    int id = rd16(fg_trk(trk));
    for (int t = 0; t < s_ntrn; t++)
        if (P.completed[t]) for (int k = 0; k < trn_nraces(t); k++) if (rd16(trn_race(t, k)) == id) return 1;
    return 0;
}

static const char *money(char *o, int n, int v) {
    const char *sg = v < 0 ? "-" : "";
    if (v < 0) v = -v;
    if (v >= 1000000) snprintf(o, n, "%s$%d,%03d,%03d", sg, v / 1000000, v / 1000 % 1000, v % 1000);
    else if (v >= 1000) snprintf(o, n, "%s$%d,%03d", sg, v / 1000, v % 1000);
    else snprintf(o, n, "%s$%d", sg, v);
    return o;
}
static int acc_is(const char *acc, const char *name) {
    size_t l = strlen(name);
    return !strncmp(acc, name, l) && (acc[l] == 0 || acc[l] == '(');
}
static const char *prm_of(const char *acc) { const char *p = strchr(acc, '('); return p ? p + 1 : ""; }
static int prm_is(const char *prm, const char *s) { size_t l = strlen(s); return !strncmp(prm, s, l) && prm[l] == ')'; }
static void fmt_time64(char *o, int n, int t64) {
    int cs = t64 * 100 / 64;
    snprintf(o, n, "%d:%02d.%02d", cs / 6000, cs / 100 % 60, cs % 100);
}

static const char *DMG_NAMES[9] = {"ENGINE", "BRAKES", "TRANSMISSION", "SUSPENSION", "SHOCKS", "SWAYBARS", "TIRES",
                                   "BODYWORK", "COSMETIC"};
static int car_field(const OwnedCar *c, const char *prm, char *o, int n) {
    char m[24];
    if (prm_is(prm, "CURRENTVALUE")) { snprintf(o, n, "%s", money(m, sizeof(m), car_value(c))); return 1; }
    if (prm_is(prm, "PURCHASEPRICE")) { snprintf(o, n, "%s", money(m, sizeof(m), c->price)); return 1; }
    if (prm_is(prm, "ASKINGPRICE")) { snprintf(o, n, "%s", money(m, sizeof(m), c->price > 0 ? c->price : car_value(c))); return 1; }
    if (prm_is(prm, "MILEAGE")) { snprintf(o, n, "%d km", c->km); return 1; }
    if (prm_is(prm, "CLASSLISTING")) { snprintf(o, n, "%s", fe_str(rd32(fg_car(c->cat) + 0x1ac))); return 1; }
    if (prm_is(prm, "OVERALLDAMAGE")) { snprintf(o, n, "%d%%", (int)(overall_damage(c) + 0.5f)); return 1; }
    if (prm_is(prm, "OVERALLDAMAGECOST")) { snprintf(o, n, "%s", money(m, sizeof(m), total_cost(c))); return 1; }
    for (int r = 0; r < 9; r++) {
        size_t l = strlen(DMG_NAMES[r]);
        if (!strncmp(prm, DMG_NAMES[r], l)) {
            if (prm_is(prm + l, "DAMAGE")) { snprintf(o, n, "%d%%", (int)(rep_damage(c, r) + 0.5f)); return 1; }
            if (prm_is(prm + l, "DAMAGECOST")) { snprintf(o, n, "%s", money(m, sizeof(m), rep_cost(c, r))); return 1; }
        }
    }
    snprintf(o, n, "%s", fg_car_name(c->cat));
    return 1;
}
static float car_bar(const OwnedCar *c, const char *prm) {
    if (prm_is(prm, "OVERALLDAMAGE")) return 1.0f - overall_damage(c) / 100.0f;
    for (int r = 0; r < 9; r++) {
        size_t l = strlen(DMG_NAMES[r]);
        if (!strncmp(prm, DMG_NAMES[r], l) && prm_is(prm + l, "DAMAGE")) return 1.0f - rep_damage(c, r) / 100.0f;
    }
    return -1;
}
static OwnedCar s_dealer_car;
static const OwnedCar *dealer_car(void) {
    if (!s_ndealer) return NULL;
    car_stock(&s_dealer_car, s_dealer[s_dsel]);
    s_dealer_car.paint = s_dcol;
    s_dealer_car.interior = s_dint;
    s_dealer_car.price = car_new_price(s_dealer[s_dsel]);
    return &s_dealer_car;
}
/* paint code of an owned car (OwnedCar.paint): body colour entry | (stripe 1 entry + 1) << 8 |
   (stripe 2 entry + 1) << 16 | stripe package << 24; 0 in a stripe field = that colour entry's own stripe colour
   (old profiles hold the bare body entry) */
static int stripe_entry(const OwnedCar *c, int which) {
    int v = c->paint >> (which * 8) & 0xff;
    return v ? v - 1 : c->paint & 0xff;
}
static int npackages(void) {
    static int n = -1;
    if (n < 0) {   /* data/cars/packages.bin: 18 bytes per package (CarModel/packages.ini, 8 packages) */
        char p[320];
        snprintf(p, sizeof(p), "%sdata/cars/packages.bin", s_base);
        FILE *f = fopen(p, "rb");
        n = 1;
        if (f) { fseek(f, 0, SEEK_END); n = (int)(ftell(f) / 18); fclose(f); if (n < 1) n = 1; if (n > 16) n = 16; }
    }
    return n;
}
static int interior_count(int cat) { int k = fg_car(cat) ? rd16(fg_car(cat) + 0x528) : 1; return k < 1 ? 1 : k > 8 ? 8 : k; }
static int evo(void) { return g_race.mode == MODE_EVOLUTION && s_have_profile; }

int career_text(const char *acc, char *o, int n) {
    const char *prm = prm_of(acc);
    char m[24];
    if (acc_is(acc, "UserList.NameInput")) { snprintf(o, n, "%s", s_input); return 1; }
    if (!evo()) return 0;
    if (acc_is(acc, "OwnedCars.Car") || acc_is(acc, "OwnedCar.ExtColour") || acc_is(acc, "OwnedCar.IntColour") ||
        acc_is(acc, "OwnedCar.S1Colour") || acc_is(acc, "OwnedCar.S2Colour") || acc_is(acc, "OwnedCar.PackageNum") ||
        acc_is(acc, "OwnedCar.DecalNum")) {
        if (!P.nowned) { snprintf(o, n, "-"); return 1; }
        if (acc_is(acc, "OwnedCar.DecalNum")) {
            int k = DECAL_NUM(&P.car[P.sel]);
            if (k < 0) snprintf(o, n, "-"); else snprintf(o, n, k < 10 ? "0%d" : "%d", k);
            return 1;
        }
        const OwnedCar *c = &P.car[P.sel];
        if (acc_is(acc, "OwnedCar.ExtColour")) { snprintf(o, n, "%d", (c->paint & 0xff) + 1); return 1; }
        if (acc_is(acc, "OwnedCar.S1Colour")) { snprintf(o, n, "%d", stripe_entry(c, 1) + 1); return 1; }
        if (acc_is(acc, "OwnedCar.S2Colour")) { snprintf(o, n, "%d", stripe_entry(c, 2) + 1); return 1; }
        if (acc_is(acc, "OwnedCar.PackageNum")) { snprintf(o, n, "%d", (c->paint >> 24 & 15) + 1); return 1; }
        if (acc_is(acc, "OwnedCar.IntColour")) { snprintf(o, n, "%d", INT_IDX(c) + 1); return 1; }
        return car_field(c, prm, o, n);
    }
    if (acc_is(acc, "DealerCar.Car")) {
        const OwnedCar *c = dealer_car();
        if (!c) { snprintf(o, n, "-"); return 1; }
        return car_field(c, prm, o, n);
    }
    if (acc_is(acc, "DealerCar.Colour")) { snprintf(o, n, "%d", s_dcol + 1); return 1; }
    if (acc_is(acc, "DealerCar.IntColour")) { snprintf(o, n, "%d", s_dint + 1); return 1; }
    if (acc_is(acc, "UsedCar.Car")) {
        used_build();
        if (!P.nused) { snprintf(o, n, "-"); return 1; }
        return car_field(&P.used[s_usel], prm, o, n);
    }
    if (acc_is(acc, "Tournament.Data")) {
        o[0] = 0;
        if (prm_is(prm, "DEALERCARPRICE") && s_ndealer) snprintf(o, n, "%s", money(m, sizeof(m), car_new_price(s_dealer[s_dsel])));
        /* the era just finished (its bonus race is open), else the current one */
        int era = P.bonus_era ? P.bonus_era : P.era;
        if (prm_is(prm, "ENDERAHEADER")) snprintf(o, n, "%s", fe_str(521 + (era - 0x209)));
        if (prm_is(prm, "ENDERADESCRIP")) {   /* the bonus race's description */
            int t = P.bonus_era ? bonus_event() : -1;
            if (t >= 0) snprintf(o, n, "%s", fe_str(rd32(trn(t) + 0x28)));
        }
        return 1;
    }
    if (acc_is(acc, "Parts.RepairShoppingList") && prm_is(prm, "TOTAL")) { repair_build(); snprintf(o, n, "%s", money(m, sizeof(m), repair_total())); return 1; }
    if (acc_is(acc, "Parts.ShoppingList") && prm_is(prm, "TOTAL")) { snprintf(o, n, "%s", money(m, sizeof(m), shop_total())); return 1; }
    if (acc_is(acc, "Parts.AllParts") && prm_is(prm, "DESC")) {
        o[0] = 0;
        /* the description string = the name string + 500 (all parts of nfs5.prt but two unused ones) */
        if (s_npl) snprintf(o, n, "%s", fe_str(rd32(prt(s_plist[s_psel]) + 4) + 500));
        return 1;
    }
    if (acc_is(acc, "Parts.AllParts") && !*prm) {   /* partsdesc title: the part's name */
        o[0] = 0;
        if (s_npl) snprintf(o, n, "%s", fe_str(rd32(prt(s_plist[s_psel]) + 4)));
        return 1;
    }
    if (acc_is(acc, "Tournament.EventType")) { snprintf(o, n, "%s", fe_str((s_evtype ? 524 : 521) + (P.era - 0x209))); return 1; }
    if (acc_is(acc, "Tournament.Tournament")) {
        tsel_fix(0);
        int loc = prm_is(prm, "LOCATION") || prm_is(prm, "RECORDTIME");
        int t = loc && P.cur >= 0 ? P.cur : s_tsel;
        const uint8_t *r = trn(t);
        o[0] = 0;
        if (!r || (!loc && !trn_visible(t))) return 1;
        if (prm_is(prm, "SHORT") || !*prm) {
            snprintf(o, n, "%s%s", fe_str(rd32(r + 0x24)), trn_open(t) ? "" : " *");
            return 1;
        }
        if (prm_is(prm, "DESCRIPTION")) { snprintf(o, n, "%s", fe_str(rd32(r + 0x28))); return 1; }
        if (prm_is(prm, "CARRESTRICTION")) { snprintf(o, n, "%s", fe_str(rd32(r + 0x2c))); return 1; }
        if (prm_is(prm, "ENTRYFEE")) { snprintf(o, n, "%s", money(m, sizeof(m), rd32(r + 0xdc))); return 1; }
        if (prm_is(prm, "PRIZEMONEY")) { snprintf(o, n, "%s", money(m, sizeof(m), rd32(r + 0xec))); return 1; }
        if (prm_is(prm, "TIMESCOMPLETED")) { snprintf(o, n, "%d", P.completed[t]); return 1; }
        if (prm_is(prm, "DIFFICULTY")) { int d = rd16(r + 0xe6); snprintf(o, n, "%s", fe_str(450 + (d < 0 ? 0 : d > 2 ? 2 : d))); return 1; }
        int k = s_rsel < trn_nraces(t) ? s_rsel : 0;
        int ti = trk_by_id(rd16(trn_race(t, k)));
        if (prm_is(prm, "LOCATION")) { snprintf(o, n, "%s", fe_str(fg_trk_title(ti))); return 1; }
        if (prm_is(prm, "RECORDTIME")) {
            int rt = record_time(ti, trn_race(t, k)[4] ? 1 : 0);
            if (rt > 0) fmt_time64(o, n, rt); else snprintf(o, n, "--:--.--");
            return 1;
        }
        return 1;
    }
    if (acc_is(acc, "Tournament.RemainingTracks")) {
        o[0] = 0;
        if (P.cur < 0) return 1;
        const uint8_t *rc = trn_race(P.cur, s_rsel);
        int ti = trk_by_id(rd16(rc));
        snprintf(o, n, "%d. %s%s", s_rsel + 1, fe_str(fg_trk_title(ti)), rc[4] ? " (R)" : "");
        return 1;
    }
    return 0;
}

/* X on the name field: the PSP's on-screen keyboard (port feature); the d-pad letter editing stays as a fallback */
void career_name_osk(void) {
    extern int osk_input(const char *title, char *buf, int maxlen);
    char b[16];
    snprintf(b, sizeof(b), "%s", s_input);
    int l = strlen(b);
    while (l > 0 && b[l - 1] == ' ') b[--l] = 0;
    if (!osk_input("Player name", b, 14)) return;
    l = strlen(b);
    while (l > 0 && b[l - 1] == ' ') b[--l] = 0;
    if (!l) return;
    snprintf(s_input, sizeof(s_input), "%s", b);
    s_cursor = l > 14 ? 14 : l;
}

int career_step(const char *acc, int d) {
    if (acc_is(acc, "UserList.NameInput")) {   /* +-1: the letter at the cursor, +-2: move the cursor */
        static const char SET[] = " ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789-_";
        int l = strlen(s_input);
        if (d == 2 || d == -2) {
            s_cursor += d / 2;
            if (s_cursor < 0) s_cursor = 0;
            if (s_cursor > l) s_cursor = l;
            if (s_cursor > 14) s_cursor = 14;
            return 1;
        }
        char ch = s_input[s_cursor] ? s_input[s_cursor] : ' ';
        const char *p = strchr(SET, ch);
        int i = p ? (int)(p - SET) : 0, ns = sizeof(SET) - 1;
        i = ((i + d) % ns + ns) % ns;
        if (s_cursor >= l) s_input[s_cursor + 1] = 0;
        s_input[s_cursor] = SET[i];
        return 1;
    }
    if (!evo()) return 0;
    if (acc_is(acc, "OwnedCars.Car")) { if (P.nowned) P.sel = ((P.sel + d) % P.nowned + P.nowned) % P.nowned; return 1; }
    if (acc_is(acc, "OwnedCar.ExtColour")) {
        if (P.nowned) {
            OwnedCar *c = &P.car[P.sel];
            int k = fg_car_colours(c->cat);
            c->paint = (c->paint & ~0xff) | ((((c->paint & 0xff) + d) % k + k) % k);
            profile_save();
        }
        return 1;
    }
    if (acc_is(acc, "OwnedCar.S1Colour") || acc_is(acc, "OwnedCar.S2Colour")) {   /* paint shop stripe colours */
        if (P.nowned) {
            OwnedCar *c = &P.car[P.sel];
            int which = acc[10] == '1' ? 1 : 2, k = fg_car_colours(c->cat);
            int e = ((stripe_entry(c, which) + d) % k + k) % k;
            c->paint = (c->paint & ~(0xff << (which * 8))) | (e + 1) << (which * 8);
            profile_save();
        }
        return 1;
    }
    if (acc_is(acc, "OwnedCar.PackageNum")) {   /* stripe package (CarModel/packages.ini; 1 = none) */
        if (P.nowned) {
            OwnedCar *c = &P.car[P.sel];
            int k = npackages(), v = (((c->paint >> 24 & 15) + d) % k + k) % k;
            c->paint = (c->paint & 0x00FFFFFF) | v << 24;
            profile_save();
        }
        return 1;
    }
    if (acc_is(acc, "OwnedCar.IntColour")) {
        if (P.nowned) {
            OwnedCar *c = &P.car[P.sel];
            int k = interior_count(c->cat);
            c->interior = (c->interior & ~0xff) | ((INT_IDX(c) + d) % k + k) % k;
            profile_save();
        }
        return 1;
    }
    if (acc_is(acc, "OwnedCar.DecalNum")) {   /* race number -1 (none) .. 99 */
        if (P.nowned) {
            OwnedCar *c = &P.car[P.sel];
            int v = (DECAL_NUM(c) + 1 + d) % 101;
            if (v < 0) v += 101;
            c->interior = (c->interior & 0xff) | v << 8;
            profile_save();
        }
        return 1;
    }
    if (acc_is(acc, "DealerCar.Car")) {
        dealer_build();
        if (s_ndealer) { s_dsel = ((s_dsel + d) % s_ndealer + s_ndealer) % s_ndealer; s_dcol = s_dint = 0; }
        return 1;
    }
    if (acc_is(acc, "DealerCar.Colour")) {
        if (s_ndealer) { int k = fg_car_colours(s_dealer[s_dsel]); s_dcol = ((s_dcol + d) % k + k) % k; }
        return 1;
    }
    if (acc_is(acc, "DealerCar.IntColour")) {
        if (s_ndealer) { int k = interior_count(s_dealer[s_dsel]); s_dint = ((s_dint + d) % k + k) % k; }
        return 1;
    }
    if (acc_is(acc, "UsedCar.Car")) { used_build(); if (P.nused) s_usel = ((s_usel + d) % P.nused + P.nused) % P.nused; return 1; }
    if (acc_is(acc, "Tournament.EventType")) { s_evtype ^= 1; tsel_fix(0); return 1; }
    if (acc_is(acc, "Tournament.Tournament")) { tsel_fix(d); return 1; }
    if (acc_is(acc, "Tournament.RemainingTracks")) { career_callback(d > 0 ? "TOURNREMAININC" : "TOURNREMAINDEC"); return 1; }
    return 0;
}

int career_list(const char *acc, int i, char *o, int n) {
    if (acc_is(acc, "UserList.UserList")) {
        if (i >= 0 && i < s_nnames) snprintf(o, n, "%s", s_names[i]);
        return s_nnames;
    }
    if (acc_is(acc, "Parts.AllParts") && evo()) {
        if (i >= 0 && i < s_npl) part_label(s_plist[i], o, n);
        return s_npl;
    }
    if (acc_is(acc, "Parts.ShoppingList") && evo()) {
        if (i >= 0 && i < s_nshop) part_label(s_shop[i], o, n);
        return s_nshop;
    }
    if ((acc_is(acc, "Parts.OwnedDamageRepairList") || acc_is(acc, "Parts.RepairShoppingList")) && evo()) {
        repair_build();
        int quote = acc_is(acc, "Parts.RepairShoppingList"), cnt = quote ? s_nrq : s_nrdl;
        if (i >= 0 && i < cnt) {
            const PartInst *pt = &P.car[P.sel].part[quote ? s_rq[i].k : s_rdl[i]];
            const char *nm = fe_str(rd32(prt(pt->part) + 4));
            char m[24];
            if (quote) snprintf(o, n, "%s (%s)	%s", nm, fe_str(s_rq[i].replace ? 10110 : 10100), money(m, sizeof(m), repair_item_cost(&s_rq[i])));
            else snprintf(o, n, "%s	%d%%", nm, (int)(pt->damage + 0.5f));
        }
        return cnt;
    }
    if (acc_is(acc, "Parts.UsedDamageList") && evo()) {
        used_build();
        if (!P.nused) return 0;
        static const int NAMES[9] = {15108, 15105, 15107, 15106, 15109, 15101, 15104, 15118, 15103};
        if (i >= 0 && i < 9) snprintf(o, n, "%s\t%d%%", fe_str(NAMES[i]), (int)(rep_damage(&P.used[s_usel], i) + 0.5f));
        return 9;
    }
    return 0;
}
int career_list_sel(const char *acc, int set) {
    if (acc_is(acc, "Parts.AllParts")) { if (set >= 0 && set < s_npl) s_psel = set; return s_psel; }
    if (acc_is(acc, "Parts.ShoppingList")) { if (set >= 0 && set < s_nshop) s_ssel = set; return s_ssel; }
    if (acc_is(acc, "Parts.OwnedDamageRepairList")) { repair_build(); if (set >= 0 && set < s_nrdl) s_rdsel = set; return s_rdsel; }
    if (acc_is(acc, "Parts.RepairShoppingList")) { repair_build(); if (set >= 0 && set < s_nrq) s_rqsel = set; return s_rqsel; }
    if (acc_is(acc, "UserList.UserList")) {
        if (set >= 0 && set < s_nnames) s_name_sel = set;
        return s_name_sel;
    }
    return 0;
}

float career_value(const char *acc) {
    if (!evo()) return -1;
    const char *prm = prm_of(acc);
    if (acc_is(acc, "OwnedCars.Car") && P.nowned) return car_bar(&P.car[P.sel], prm);
    if (acc_is(acc, "UsedCar.Car") && P.nused) return car_bar(&P.used[s_usel], prm);
    return -1;
}

int career_enabled(const FeCtl *c) {
    if (evo() && !strcmp(c->cb, "SELLCAR")) return P.nowned > 0;
    if (evo() && !strcmp(c->cb, "DONTSELLCAR")) return 0;   /* selling is immediate here: no market listing */
    return 1;
}

void career_enter(const char *screen) {
    if (!evo()) return;
    if (!strcmp(screen, "dealership")) dealer_build();
    if (!strncmp(screen, "usedcars", 8)) used_build();
    if (!strcmp(screen, "parts")) { s_nshop = 0; parts_build(); }
    if (!strcmp(screen, "tournament")) { if (P.cur >= 0) s_tsel = P.cur; tsel_fix(0); }
    if (!strcmp(screen, "prerace") && P.cur >= 0 && (s_rsel >= trn_nraces(P.cur) || P.race[s_rsel].done))
        career_callback("TOURNREMAININC");
}

int career_can_race(const char *screen) {
    if (g_race.mode == MODE_EVOLUTION) return !strcmp(screen, "prerace") && P.cur >= 0;
    return g_race.mode == MODE_QUICK || g_race.mode == MODE_KNOCKOUT || g_race.mode == MODE_QUICKKO;
}

/* enter the selected tournament: pays the entry fee; a bonus race lends its car */
static int tournament_enter(void) {
    int t = s_tsel;
    if (P.cur == t) return 0;
    if (!trn(t) || !trn_open(t)) { fe_message("This event is not open yet."); return -1; }
    if (P.cur >= 0) { fe_message("Finish or forfeit the current tournament first."); return -1; }
    if (trn_type(t) != 2) {
        if (!P.nowned) { fe_message("You need a car: visit the dealer or the used car market in the garage."); return -1; }
        if (!car_allowed(t, P.car[P.sel].cat)) { fe_message(fe_str(rd32(trn(t) + 0x2c))); return -1; }
        int fee = rd32(trn(t) + 0xdc);
        if (P.cash < fee) { fe_message("You cannot afford the entry fee."); return -1; }
        P.cash -= fee;
    }
    P.cur = t;
    P.cur_car = trn_type(t) == 2 ? -1 : P.sel;
    memset(P.race, 0, sizeof(P.race));
    s_rsel = 0;
    profile_save();
    return 0;
}

static void tournament_finish(void) {
    int t = P.cur, l = trn_list(t);
    int rank = standing(t, 0);
    char msg[256], m[24];
    P.cur = -1;
    if (trn_type(t) == 2) {   /* bonus race: the prize car when won */
        if (rank == 1) {
            OwnedCar c;
            int cat = car_by_id(rd16(trn(t) + 0x30));
            if (cat >= 0 && P.nowned < MAX_OWNED) { car_stock(&c, cat); c.price = 0; add_car(&c); }
            snprintf(msg, sizeof(msg), "%s", fe_str(rd32(trn(t) + 0x24)));
            int k = strlen(msg);
            snprintf(msg + k, sizeof(msg) - k, ": %s", cat >= 0 ? fg_car_name(cat) : "");
        } else snprintf(msg, sizeof(msg), "%s", HUD(18156));
        P.completed[t]++;
        P.bonus_era = 0;
    } else {
        int prize = rank <= 8 ? rd32(trn(t) + 0xec + (rank - 1) * 4) : 0;
        P.cash += prize;
        if (l >= 0x20c || rank <= 3) {
            P.completed[t]++;
            snprintf(msg, sizeof(msg), "%s: %s  -  %s", fe_str(rd32(trn(t) + 0x24)), HUD(18116 + rank - 1), money(m, sizeof(m), prize));
            if (l < 0x20c && P.completed[t] == 1) {   /* first completion: the year moves on [0x503ad0] */
                for (int k = 0; k < 16; k++) if (YEARS[k] == P.year) { P.year = YEARS[k + 1]; break; }
                int all = 1;
                for (int i = 0; i < s_ntrn; i++) if (trn_list(i) == l && trn_type(i) != 2 && !P.completed[i]) all = 0;
                if (all) {
                    P.bonus_era = l;
                    if (l == 0x20b) P.career_done = 1; else P.era = l + 1;
                    int k = strlen(msg);
                    snprintf(msg + k, sizeof(msg) - k, "  -  %s complete!", fe_str(521 + (l - 0x209)));
                }
            }
        } else snprintf(msg, sizeof(msg), "%s", HUD(18160));
    }
    /* an era finished: the victory room presents the bonus race's prize car (VictoryRoom.lay: practice run,
       info = the era message with the prize race, decline = skip the bonus race) */
    if (P.bonus_era && bonus_prize_cat() >= 0) fe_goto("victoryroom");
    fe_message(msg);
    profile_save();
}

/* autotest: load a profile and enter Evolution (0 = ok) */
int career_autoload(const char *name) {
    if (profile_load(name)) return -1;
    g_race.mode = MODE_EVOLUTION;
    return 0;
}

int career_callback(const char *cb) {
    if (evo()) { int r = repair_callback(cb); if (r != CB_UNKNOWN) return r; }
    if (!strcmp(cb, "SETTYPECAREERMODE")) {
        g_race.mode = MODE_EVOLUTION;
        if (!s_have_profile) { profiles_scan(); fe_goto("selectname"); return -1; }
        fe_goto("tournament");
        return -1;
    }
    if (!strcmp(cb, "LOADGAMEBUTTON")) { profiles_scan(); fe_goto("selectname"); return -1; }
    /* profiles */
    if (!strcmp(cb, "CREATEPLAYERENTER")) { strcpy(s_input, "Player"); s_cursor = 6; s_pick = 8; return 0; }
    if (!strncmp(cb, "DRIVERPICK", 10)) { s_pick = atoi(cb + 10); return -1; }   /* 0x4cf940 */
    if (!strcmp(cb, "CANCELCREATEPLAYER")) { fe_back(1); return -1; }
    if (!strcmp(cb, "CREATEPLAYERDONE")) {
        int l = strlen(s_input);
        while (l > 0 && s_input[l - 1] == ' ') s_input[--l] = 0;
        if (!l) return -1;
        profile_new(s_input);
        profile_save();
        profiles_scan();
        fe_back(1);                            /* createplayer */
        if (s_startup && !strcmp(fe_screen(), "selectname")) { s_startup = 0; fe_back(1); return -1; }
        if (g_race.mode == MODE_EVOLUTION) { fe_back(1); fe_goto("tournament"); }
        if (g_race.mode == MODE_FACTORY) { fe_back(1); fe_goto("factorydriver"); }
        return -1;
    }
    if (!strcmp(cb, "SETNAMETHENBACK")) {
        if (s_name_sel < s_nnames && profile_load(s_names[s_name_sel]) == 0) {
            fe_back(1);
            if (s_startup) { s_startup = 0; return -1; }
            if (g_race.mode == MODE_EVOLUTION) fe_goto("tournament");
            if (g_race.mode == MODE_FACTORY) fe_goto("factorydriver");
        }
        return -1;
    }
    if (!strcmp(cb, "REMOVEPLAYER")) {
        if (s_name_sel < s_nnames) {
            char p[320];
            save_path(p, sizeof(p), s_names[s_name_sel]);
            sceIoRemove(p);
            if (s_have_profile && !strcmp(P.name, s_names[s_name_sel])) s_have_profile = 0;
            profiles_scan();
        }
        return -1;
    }
    if (!evo()) return CB_UNKNOWN;
    char m[24], msg[160];
    /* garage */
    if (!strcmp(cb, "SELLCAR")) {
        if (!P.nowned) return -1;
        if (P.cur >= 0 && P.cur_car == P.sel) { fe_message("This car is entered in a tournament."); return -1; }
        int v = car_value(&P.car[P.sel]);
        P.cash += v;
        for (int i = P.sel; i < P.nowned - 1; i++) { P.car[i] = P.car[i + 1]; memcpy(P.tune[i], P.tune[i + 1], sizeof(P.tune[i])); }
        P.nowned--;
        if (P.cur_car > P.sel) P.cur_car--;
        if (P.sel >= P.nowned) P.sel = P.nowned ? P.nowned - 1 : 0;
        snprintf(msg, sizeof(msg), "Sold for %s.", money(m, sizeof(m), v));
        fe_message(msg);
        profile_save();
        return -1;
    }
    if (!strcmp(cb, "DONTSELLCAR") || !strcmp(cb, "GOTOQUICKFIX")) return 0;
    if (!strcmp(cb, "QUICKFIX")) {
        if (!P.nowned) return -1;
        OwnedCar *c = &P.car[P.sel];
        int cost = total_cost(c);
        if (cost > P.cash) { fe_message("You cannot afford the repairs."); return -1; }
        P.cash -= cost;
        for (int k = 0; k < c->nparts; k++) c->part[k].damage = 0;
        memset(c->zone, 0, sizeof(c->zone));
        snprintf(msg, sizeof(msg), "Repaired for %s.", money(m, sizeof(m), cost));
        fe_message(msg);
        profile_save();
        return -1;
    }
    /* dealer and used cars */
    if (!strcmp(cb, "DEALERCARINC")) { career_step("DealerCar.Car", 1); return -1; }
    if (!strcmp(cb, "DEALERCARDEC")) { career_step("DealerCar.Car", -1); return -1; }
    if (!strcmp(cb, "BUYCAR")) {
        OwnedCar c;
        int price, used = !strncmp(fe_screen(), "usedcars", 8);
        if (used) {
            used_build();
            if (!P.nused) return -1;
            c = P.used[s_usel];
            price = c.price > 0 ? c.price : car_value(&c);
        } else {
            const OwnedCar *d = dealer_car();
            if (!d) return -1;
            c = *d;
            price = d->price;
        }
        if (P.nowned >= MAX_OWNED) { fe_message("Your garage is full."); return -1; }
        if (price > P.cash) { fe_message("You cannot afford this car."); return -1; }
        P.cash -= price;
        c.price = price;
        add_car(&c);
        if (used) {
            for (int i = s_usel; i < P.nused - 1; i++) P.used[i] = P.used[i + 1];
            P.nused--;
            if (s_usel >= P.nused) s_usel = 0;
        }
        snprintf(msg, sizeof(msg), "%s bought for %s.", fg_car_name(c.cat), money(m, sizeof(m), price));
        fe_message(msg);
        profile_save();
        return -1;
    }
    if (!strcmp(cb, "CHANGEDECAL")) {   /* X: number on (the last one, else 1) / off */
        if (P.nowned) {
            OwnedCar *c = &P.car[P.sel];
            static int last = 1;
            int k = DECAL_NUM(c);
            if (k >= 0) last = k;
            c->interior = (c->interior & 0xff) | (k >= 0 ? 0 : last + 1) << 8;
            profile_save();
        }
        return -1;
    }
    /* used cars: the damage view (usedcars) and the parts view (usedcarsp, fe_data.compile_used_views) */
    if (!strcmp(cb, "SHOWPARTS")) { fe_back(1); fe_goto("usedcarsp"); return -1; }
    if (!strcmp(cb, "SHOWDAMAGE")) { fe_back(1); fe_goto("usedcars"); return -1; }
    /* parts shop */
    if (!strcmp(cb, "BUYPARTCALLBACK")) {
        if (s_npl && s_nshop < 16) {
            int pi = s_plist[s_psel], dup = 0;
            for (int i = 0; i < s_nshop; i++) if (s_shop[i] == pi) dup = 1;
            if (!dup) s_shop[s_nshop++] = pi;
        }
        return -1;
    }
    if (!strcmp(cb, "REMOVEITEMCALLBACK")) {
        if (s_nshop) { for (int i = s_ssel; i < s_nshop - 1; i++) s_shop[i] = s_shop[i + 1]; s_nshop--; if (s_ssel >= s_nshop) s_ssel = 0; }
        return -1;
    }
    if (!strcmp(cb, "CLEARLISTCALLBACK")) { s_nshop = 0; return -1; }
    if (!strcmp(cb, "PURCHASECALLBACK")) {
        if (!s_nshop || !P.nowned) return -1;
        int total = shop_total();
        if (total > P.cash) { fe_message("You cannot afford these parts."); return -1; }
        OwnedCar *oc = &P.car[P.sel];
        for (int i = 0; i < s_nshop; i++) {
            int k = part_slot_like(oc, s_shop[i]);
            if (k < 0 && oc->nparts < MAX_PARTS) k = oc->nparts++;
            if (k < 0) continue;
            oc->part[k].part = s_shop[i];
            oc->part[k].damage = 0;
        }
        P.cash -= total;
        oc->price += total;
        snprintf(msg, sizeof(msg), "Parts installed for %s.", money(m, sizeof(m), total));
        s_nshop = 0;
        parts_build();
        fe_message(msg);
        profile_save();
        return -1;
    }
    if (!strcmp(cb, "SELLPARTCALLBACK")) {   /* the upgrade of the selected kind goes back to the stock part */
        if (!s_npl || !P.nowned) return -1;
        OwnedCar *oc = &P.car[P.sel];
        int k = part_slot_like(oc, s_plist[s_psel]);
        if (k < 0) return -1;
        const uint8_t *r = fg_car(oc->cat);
        int stock = -1, ns = rd16(r + 0x3bc);
        for (int q = 0; q < ns; q++) {
            int pi = prt_by_id(rd16(r + 0x3be + q * 2));
            if (pi >= 0 && pi == oc->part[k].part) { fe_message("This is the stock part."); return -1; }
            const uint8_t *a = prt(pi), *b = prt(oc->part[k].part);
            if (a && b && rd16(a + 0x26) == rd16(b + 0x26) && !strcmp((const char *)a + 0x28, (const char *)b + 0x28)) stock = pi;
        }
        if (stock < 0) return -1;
        int v = (int)(part_value_base(oc->part[k].part) * (100.0f - oc->part[k].damage) / 100.0f);   /* 0x518900 */
        P.cash += v;
        oc->part[k].part = stock;
        oc->part[k].damage = 0;
        snprintf(msg, sizeof(msg), "Part sold for %s.", money(m, sizeof(m), v));
        parts_build();
        fe_message(msg);
        profile_save();
        return -1;
    }
    /* tournaments */
    if (!strcmp(cb, "FORFEITTOURNY")) {
        P.cur = -1;
        profile_save();
        fe_back(1);
        return -1;
    }
    if (!strcmp(cb, "TOURNREMAININC") || !strcmp(cb, "TOURNREMAINDEC")) {
        if (P.cur < 0) return -1;
        int n = trn_nraces(P.cur), d = cb[10] == 'I' ? 1 : -1;
        for (int k = 0; k < n; k++) {
            s_rsel = ((s_rsel + d) % n + n) % n;
            if (!P.race[s_rsel].done) break;
        }
        return -1;
    }
    /* test drives: the location screen of the room, then a drive alone on the chosen track */
    if (!strcmp(cb, "TESTDRIVE")) {
        const char *s = fe_screen();
        if (!strcmp(s, "victoryroom")) { if (bonus_prize_cat() >= 0) { s_td_prize = 1; fe_goto("testdriveoval"); } return -1; }
        s_td_prize = 0;
        if (!strcmp(s, "dealership")) { if (s_ndealer) fe_goto("testdriveoval"); return -1; }
        if (!strncmp(s, "usedcars", 8)) { if (P.nused) fe_goto("testdrivesquare"); return -1; }
        if (!P.nowned) { fe_message("You need a car: visit the dealer or the used car market in the garage."); return -1; }
        fe_goto("testdrivecarsetup");
        return -1;
    }
    if (!strcmp(cb, "TESTDRIVENEW") || !strcmp(cb, "TESTDRIVEUSED") || !strcmp(cb, "TESTDRIVECARSETUP")) {
        s_td = s_td_prize ? 4 : cb[9] == 'N' ? 1 : cb[9] == 'U' ? 2 : 3;
        s_td_prize = 0;
        fe_back(1);
        return FE_RACE;
    }
    if (!strcmp(cb, "PLAYGAME")) return P.cur >= 0 && !strcmp(fe_screen(), "prerace") ? FE_RACE : -1;
    if (!strcmp(cb, "DECLINE") && !strcmp(fe_screen(), "victoryroom")) {   /* skip the bonus race */
        P.bonus_era = 0;
        profile_save();
        fe_back(1);
        return -1;
    }
    if (!strcmp(cb, "GOBACKMINUSONE") && !strcmp(fe_screen(), "victorymessage")) { fe_back(1); return -1; }
    return CB_UNKNOWN;
}

/* the prerace button of the tournament screen enters the event */
int career_goto(const char *dest) {
    if (evo() && !strcmp(dest, "prerace") && !strcmp(fe_screen(), "tournament")) return tournament_enter();
    return 0;
}

/* the player's picture (driver<k>.img = ALLdrivr.fsh shape k); -1 = none */
static int picture_now(void) {
    if (!strcmp(fe_screen(), "selectname")) return s_name_sel < s_nnames ? s_pics[s_name_sel] : -1;
    return s_have_profile ? P.picture : -1;
}
static void draw_picture(int k, int x, int y, int w, int h) {
    static FeImg img[9];
    if (k < 0 || k > 8) return;
    if (!img[k].px) { char rel[16]; snprintf(rel, sizeof(rel), "driver%d.img", k); fe_img_load(&img[k], rel); }
    if (img[k].px) fe_img_draw(&img[k], x, y, w, h, 0xFFFFFFFF);
}

int factory_licence(void);
/* licence card (NFS5.BADGE, 0x4cf3e0): License<level>.fsh with its shadows at +0xf4 / +0x83, the player's name in
   Univers14b centred at +0x7a, +0xb (colour 0x5d8e60 by level), the title (strings 3496 + level, 3485 + level for
   the female pictures 4..7) in Univers10b black at +0x62, +0x32; level = 0x51ae00 (none before the first pass) */
static void draw_badge(const FeCtl *c) {
    static FeImg card[4], shd[2];
    int lv = factory_licence();
    if (lv < 0 || lv > 3) return;
    if (!card[lv].px) { char rel[16]; snprintf(rel, sizeof(rel), "lic%d.img", lv); fe_img_load(&card[lv], rel); }
    for (int k = 0; k < 2; k++) if (!shd[k].px) { char rel[16]; snprintf(rel, sizeof(rel), "licshd%d.img", k); fe_img_load(&shd[k], rel); }
    if (!card[lv].px) return;
    if (c->ex[0]) { fe_img_draw(&card[lv], c->x, c->y, c->w, c->h, 0xFFFFFFFF); return; }   /* MINIBADGE */
    fe_img_draw(&shd[0], c->x + 0xf4 * 3 / 4, c->y, shd[0].w, shd[0].h, 0xFFFFFFFF);
    fe_img_draw(&shd[1], c->x, c->y + 0x83 * 272 / 480, shd[1].w, shd[1].h, 0xFFFFFFFF);
    fe_img_draw(&card[lv], c->x, c->y, card[lv].w, card[lv].h, 0xFFFFFFFF);
    static const uint32_t NAME_COL[4] = {0xFFFFFFFF, 0xFF0000D2, 0xFF000000, 0xFF000000};
    fe_text(5, c->x + 0x7a * 3 / 4, c->y + 0xb * 272 / 480, career_player_name(), NAME_COL[lv], 1);
    int fem = s_have_profile && P.picture >= 4 && P.picture <= 7;
    /* +3: the "TITLE:" label above it (card +101, +39) is taller in our font than on the PC */
    fe_text(4, c->x + 0x62 * 3 / 4, c->y + 0x32 * 272 / 480 + 3, fe_str((fem ? 3485 : 3496) + lv), 0xFF000000, 0);
}

void career_draw_ctl(const FeCtl *c, int focused) {
    if (c->type == CT_DRIVERPIC) {
        if (!c->ex[1]) { draw_picture(picture_now(), c->x, c->y, c->w, c->h); return; }
        draw_picture(c->ex[0], c->x, c->y, c->w, c->h);
        if (c->ex[0] == s_pick && !focused) {   /* the chosen driver */
            fe_rect(c->x - 2, c->y - 2, c->w + 4, 2, 0xFFFFFFFF); fe_rect(c->x - 2, c->y + c->h, c->w + 4, 2, 0xFFFFFFFF);
            fe_rect(c->x - 2, c->y, 2, c->h, 0xFFFFFFFF); fe_rect(c->x + c->w, c->y, 2, c->h, 0xFFFFFFFF);
        }
        return;
    }
    if (c->type == CT_BADGE) { draw_badge(c); return; }
    if (c->type != CT_INPUT) return;
    int h = c->h > 4 ? c->h : 12;
    fe_rect(c->x, c->y, c->w, h, 0xC0000000);
    fe_text(5, c->x + 3, c->y + 1, s_input, 0xFFFFFFFF, 0);
    if (focused) {
        char t[16];
        memcpy(t, s_input, s_cursor);
        t[s_cursor] = 0;
        fe_rect(c->x + 3 + fe_text_width(5, t), c->y + h - 2, 5, 1, 0xFF00BBFF);
    }
}

/* name of the car a 3D-car control shows */
const char *career_car3d(const char *acc) {
    if (!evo()) return NULL;
    if (acc_is(acc, "OwnedCars.Car")) return P.nowned ? fg_car_name(P.car[P.sel].cat) : "";
    if (acc_is(acc, "DealerCar.Car")) return s_ndealer ? fg_car_name(s_dealer[s_dsel]) : "";
    if (acc_is(acc, "UsedCar.Car")) return P.nused ? fg_car_name(P.used[s_usel].cat) : "";
    return NULL;
}
/* catalogue index and body colour (GE order) of the car a 3D-car control shows; -2 = not a career control */
/* dealer room row: position of the car a 3D control shows in its list (DealerCar: the dealer's models of the year,
   UsedCar: the offers) */
int career_dealer_row(const char *acc, int *idx, int *n) {
    if (!evo()) return 0;
    if (!strncmp(acc, "DealerCar", 9)) { dealer_build(); *idx = s_dsel; *n = s_ndealer; return s_ndealer > 0; }
    if (!strncmp(acc, "UsedCar", 7)) { *idx = s_usel; *n = P.nused; return P.nused > 0; }
    return 0;
}
int career_car3d_cat(const char *acc, uint32_t *paint) {
    if (!evo()) return -2;
    if (acc_is(acc, "OwnedCars.Car")) {
        if (!P.nowned) return -1;
        *paint = fg_car_colour_rgb(P.car[P.sel].cat, P.car[P.sel].paint);
        fg_car3d_hint(P.car[P.sel].paint, P.car[P.sel].interior);
        return P.car[P.sel].cat;
    }
    if (acc_is(acc, "DealerCar.Car")) {
        if (!s_ndealer) return -1;
        *paint = fg_car_colour_rgb(s_dealer[s_dsel], s_dcol);
        fg_car3d_hint(s_dcol, s_dint);
        return s_dealer[s_dsel];
    }
    if (acc_is(acc, "UsedCar.Car")) {
        if (!P.nused) return -1;
        *paint = fg_car_colour_rgb(P.used[s_usel].cat, P.used[s_usel].paint);
        fg_car3d_hint(P.used[s_usel].paint, P.used[s_usel].interior);
        return P.used[s_usel].cat;
    }
    if (acc_is(acc, "PrizeCars.Car")) {
        int cat = bonus_prize_cat();
        *paint = cat >= 0 ? fg_car_colour_rgb(cat, 0) : 0;
        return cat;
    }
    return -2;
}
/* colour of a colour box (GE order); 0 = not a career control */
int career_colour(const char *acc, uint32_t *rgb) {
    if (!evo()) return 0;
    if (acc_is(acc, "DealerCar.Colour") && s_ndealer) { *rgb = fg_car_colour_rgb(s_dealer[s_dsel], s_dcol); return 1; }
    if (acc_is(acc, "OwnedCar.ExtColour") && P.nowned) { *rgb = fg_car_colour_rgb(P.car[P.sel].cat, P.car[P.sel].paint); return 1; }
    if ((acc_is(acc, "OwnedCar.S1Colour") || acc_is(acc, "OwnedCar.S2Colour")) && P.nowned) {
        int which = acc[10] == '1' ? 1 : 2;
        *rgb = fg_car_stripe_rgb(P.car[P.sel].cat, stripe_entry(&P.car[P.sel], which), which);
        return 1;
    }
    if (acc_is(acc, "DealerCar.IntColour") || acc_is(acc, "OwnedCar.IntColour")) {
        int cat = acc[0] == 'D' ? (s_ndealer ? s_dealer[s_dsel] : -1) : (P.nowned ? P.car[P.sel].cat : -1);
        int k = acc[0] == 'D' ? s_dint : P.nowned ? INT_IDX(&P.car[P.sel]) : 0;
        const uint8_t *r = fg_car(cat);
        if (!r) return 0;
        const uint8_t *e = r + 0x530 + k * 16;   /* interior colours: 16-byte entries, bytes A R G B */
        *rgb = e[1] | e[2] << 8 | e[3] << 16;
        return 1;
    }
    return 0;
}

/* name, year and cash on the Evolution screens; the standings on the prerace screen */
void career_draw_screen(const char *screen) {
    if (!evo()) return;
    static const char *EVO[] = {"tournament", "prerace", "garage", "dealership", "usedcars", "usedcarsp", "repair", "parts",
                                "paintshop", "carsetup", NULL};
    int show = 0;
    for (int i = 0; EVO[i]; i++) if (!strcmp(screen, EVO[i])) show = 1;
    if (!show) return;
    char b[64], m[24];
    snprintf(b, sizeof(b), "%s   %d   %s", P.name, P.year, money(m, sizeof(m), P.cash));
    fe_text(5, 474, 4, b, 0xFF00BBFF, 2);
    if (!strcmp(screen, "prerace") && P.cur >= 0) {
        int t = P.cur, np = trn_nopp(t) + 1, y = 112;
        fe_text(5, 250, y - 14, HUD(18132), 0xFF00BBFF, 0);
        for (int p = 0; p < np; p++) {
            int pts = 0, mon = 0;
            for (int k = 0; k < trn_nraces(t); k++) if (P.race[k].done) { pts += P.race[k].pts[p]; mon += P.race[k].money[p]; }
            const char *nm = p == 0 ? P.name : fe_str(career_driver_sid(driver_by_id(rd16(trn_opp(t, p - 1)))));
            uint32_t c = p == 0 ? 0xFF00BBFF : 0xFFFFFFFF;
            snprintf(b, sizeof(b), "%d", standing(t, p));
            fe_text(4, 250, y, b, c, 0);
            fe_text(4, 264, y, nm, c, 0);
            snprintf(b, sizeof(b), "%d", pts);
            fe_text(4, 380, y, b, c, 2);
            fe_text(4, 460, y, money(m, sizeof(m), mon), c, 2);
            y += 10;
        }
        int done = 0;
        for (int k = 0; k < trn_nraces(t); k++) done += P.race[k].done;
        snprintf(b, sizeof(b), "%d / %d", done, trn_nraces(t));
        fe_text(4, 460, y + 4, b, 0xFFC0C0C0, 2);
    }
}

/* the car a SHOWCASE.* button shows */
int career_showcase_cat(const char *which) {
    if (!strcmp(which, "DEALERCAR")) return s_ndealer ? s_dealer[s_dsel] : -1;
    if (!strcmp(which, "USEDCAR")) return P.nused ? P.used[s_usel].cat : -1;
    if (!strcmp(which, "OWNEDCAR")) return P.nowned ? P.car[P.sel].cat : -1;
    return -1;
}

/* ------------------------------------------------------------------ test drives */
/* pending test drive: 1 dealer car, 2 used car, 3 the selected owned car; the drive changes nothing in the career */
int career_testdrive_setup(CareerRace *cr) {
    int td = s_td;
    s_td = 0;
    if (!td || !s_have_profile) return -1;
    memset(cr, 0, sizeof(*cr));
    cr->track = g_race.track;
    cr->laps = 1;
    cr->n = 1;
    cr->driver[0] = -1;
    const OwnedCar *c = NULL;
    if (td == 1 && s_ndealer) {
        cr->cat[0] = s_dealer[s_dsel];
        cr->paint[0] = fg_car_colour_rgb(cr->cat[0], s_dcol);
        g_player_interior = s_dint;
        g_player_pcode = s_dcol;
        return 0;
    }
    if (td == 4) {   /* practice run of the prize car */
        cr->cat[0] = bonus_prize_cat();
        if (cr->cat[0] < 0) return -1;
        cr->paint[0] = fg_car_colour_rgb(cr->cat[0], 0);
        g_player_interior = -1;
        g_player_pcode = -1;
        return 0;
    }
    if (td == 2 && P.nused) c = &P.used[s_usel];
    if (td == 3 && P.nowned) c = &P.car[P.sel];
    if (!c) return -1;
    if (td == 3) cr->tune = P.tune[P.sel];
    g_player_interior = c->interior;
    g_player_pcode = c->paint;
    cr->cat[0] = c->cat;
    cr->paint[0] = fg_car_colour_rgb(c->cat, c->paint);
    memcpy(cr->zone, c->zone, sizeof(cr->zone));
    for (int k = 0; k < c->nparts && k < 20; k++) {
        cr->part_dmg[cr->nparts[0]] = c->part[k].damage;
        cr->parts[0][cr->nparts[0]++] = prt(c->part[k].part);
    }
    return 0;
}

/* ------------------------------------------------------------------ races of the career */
int career_race_setup(CareerRace *cr) {
    if (!evo() || P.cur < 0) return -1;
    int t = P.cur;
    const uint8_t *rc = trn_race(t, s_rsel);
    memset(cr, 0, sizeof(*cr));
    cr->track = trk_by_id(rd16(rc));
    if (cr->track < 0) cr->track = 0;
    cr->laps = rd16(rc + 2) > 0 ? rd16(rc + 2) : 1;
    cr->direction = rc[4] ? 1 : 0;
    cr->n = trn_nopp(t) + 1;
    /* traffic (race setup 0x4fc0b0, Evolution branch 0x4fc5bf): with the flag +0x380 the record lists the traffic
       models (7 x u16 car ids from +0x382) and every nonzero id is one traffic car; else +0xe0 indexes the table
       0x5db458 {0, 2, 4, 8}. Only the open road events (+0xe9) have any: the 356 Challenge 4 cars, 914/944/Turbo
       Trophy and AWD Challenge their 7 listed ones. */
    const uint8_t *tr = trn(t);
    if (tr && tr[0x380]) {
        for (int k = 0; k < 7; k++) {
            int id = rd16(tr + 0x382 + 2 * k), ci = id ? car_by_id(id) : -1;
            if (!id) continue;
            cr->traffic++;
            if (ci >= 0 && cr->ntcat < 8) cr->tcat[cr->ntcat++] = ci;
        }
    } else if (tr) {
        static const int dens[4] = {0, 2, 4, 8};
        cr->traffic = dens[rd16(tr + 0xe0) & 3];
    }
    if (P.cur_car >= 0 && P.cur_car < P.nowned) {
        const OwnedCar *c = &P.car[P.cur_car];
        cr->tune = P.tune[P.cur_car];
        g_player_interior = c->interior;
        g_player_pcode = c->paint;
        cr->cat[0] = c->cat;
        cr->paint[0] = fg_car_colour_rgb(c->cat, c->paint);
        memcpy(cr->zone, c->zone, sizeof(cr->zone));
        for (int k = 0; k < c->nparts && k < 20; k++) {
            cr->part_dmg[cr->nparts[0]] = c->part[k].damage;
            cr->parts[0][cr->nparts[0]++] = prt(c->part[k].part);
        }
    } else {   /* bonus race: the prize car */
        cr->cat[0] = car_by_id(rd16(trn(t) + 0x30));
        cr->paint[0] = fg_car_colour_rgb(cr->cat[0], 0);
    }
    cr->driver[0] = -1;
    for (int p = 1; p < cr->n; p++) {
        const uint8_t *e = trn_opp(t, p - 1);
        cr->driver[p] = driver_by_id(rd16(e));
        cr->cat[p] = car_by_id(rd16(e + 2));
        const uint8_t *col = e + 0x38;    /* paint entry at +0x34 like the car's (+0x3e8): flags, body A R G B */
        cr->paint[p] = col[1] | col[2] << 8 | col[3] << 16;
        cr->stripe[p][0] = col[5] | col[6] << 8 | col[7] << 16;      /* +0x3c / +0x40 stripe colours 1/2 */
        cr->stripe[p][1] = col[9] | col[10] << 8 | col[11] << 16;
        cr->has_stripe[p] = 1;
        if (cr->cat[p] < 0) cr->cat[p] = cr->cat[0];
        int np = rd16(e + 4);   /* the opponent's parts: u16 count + ids */
        for (int k = 0; k < np && k < 20 && 6 + k * 2 < 0x34; k++) {
            const uint8_t *pr = prt(prt_by_id(rd16(e + 6 + k * 2)));
            if (pr) cr->parts[p][cr->nparts[p]++] = pr;
        }
    }
    return 0;
}

/* a finished race: place per participant (1..n), the player's damage zones (0..100) and the distance driven */
void career_race_done(const int *place, int n, const float zone[10], const float part_dmg[20], float km) {
    if (P.cur < 0) return;
    int t = P.cur;
    const uint8_t *rc = trn_race(t, s_rsel);
    RaceState *rs = &P.race[s_rsel];
    rs->done = 1;
    float worst = 0;
    for (int z = 0; z < 10; z++) if (zone[z] > worst) worst = zone[z];
    for (int p = 0; p < n && p < 8; p++) {
        int pl = place[p] > 0 && place[p] <= n ? place[p] : n;
        rs->pts[p] = (int16_t)(n - pl + 1);             /* the win is worth 8 with 8 cars [0x504370] */
        rs->money[p] = rd32(rc + 8 + (pl - 1) * 4);
    }
    /* bonus [+0x28] for a car that came through below the race's damage threshold [+0x2c] (approx) */
    if (worst / 100.0f < f32(rc + 0x2c)) rs->money[0] += rd32(rc + 0x28);
    P.cash += rs->money[0];
    /* the car keeps its zone damage and its parts' damage (0x493cf0) */
    if (P.cur_car >= 0 && P.cur_car < P.nowned) {
        OwnedCar *oc = &P.car[P.cur_car];
        memcpy(oc->zone, zone, sizeof(oc->zone));
        oc->km += (int)km;
        for (int k = 0; k < oc->nparts && k < 20; k++) oc->part[k].damage = part_dmg[k];
    }
    int all = 1;
    for (int k = 0; k < trn_nraces(t); k++) if (!P.race[k].done) all = 0;
    if (all) {
        tournament_finish();
        if (!strcmp(fe_screen(), "prerace")) fe_back(1);
    } else {
        career_callback("TOURNREMAININC");
        char m[24], msg[96];
        snprintf(msg, sizeof(msg), "%s %s", HUD(18116 + (place[0] > 0 ? place[0] : n) - 1), money(m, sizeof(m), rs->money[0]));
        fe_message(msg);
    }
    profile_save();
}
