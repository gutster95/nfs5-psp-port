/* Factory Driver mode (see factory.h).
 *
 * nfs5.fac record (240 bytes): +0 briefing sid (+1 title), +8 level 1..3, +0xc end-of-level sid, +0x1e narrator
 * (string 2500 + n), +0x20 track id, +0x22 laps, +0x24 scenario number (<track>_st<n>.scn, 0 = plain race),
 * +0x26 cops, +0x28 lighting (2 = night), +0x3f picture code, +0x58/5c/60 PASSID1..3, +0x64/68/6c FAILID1..3
 * (hud.loc), +0x70 car id, +0x72 part count + ids from +0x74, +0xa0 paint, +0xc1/+0xc2 TIMELIMIT, +0xc4/+0xc6
 * DAMAGELIMIT, +0xc8/+0xca/+0xcc CONELIMIT, +0xce TCONEPENALTY, +0xd0/+0xd2 MINRANK, +0xd4 5 x (driver, car).
 *
 * Front end (0x5198a0 and the post-race routing at 0x4d5xxx): entering the mode shows factwelcome once, then
 * factfirst once when the current mission is the first after the applying test (briefing sid 3015), otherwise the
 * mission briefing. The current mission is the first one not passed (0x51ae80). After a race: levelvictory when
 * the last mission played finished its level (0x51af90), factoryvictory when all are passed (0x51b020).
 * Prize car: FDPrizeCars.Car = the current mission's +0x10 (0x51b050; per level: 911 Carrera RS, Boxster, 911 Turbo
 * in factory colours); here factoryvictory is shown at the end of every level with that level's car, and
 * ACCEPTPRIZECAR puts it into the profile's garage (approx: the original's routing was only traced for the end).
 * Not done: cops (+0x26), weather (+0x54), night lighting. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "factory.h"
#include "race.h"
#include "mission.h"

#define FAC_REC 240

int16_t *career_fac_done(void);
int *career_fac_flags(void);
void career_save(void);
int career_has_profile(void);
void career_pick_profile(void);
int career_car_by_id(int id);
int career_trk_by_id(int id);
int career_driver_by_id(int id);
const uint8_t *career_part_by_id(int id);

static uint8_t *s_fac;
static int s_nfac;
static int s_last = -1;        /* the mission played last (0x69c8f0) */
static int s_auto;             /* entering factorydriver opens its popup */
static int s_profile;          /* Factory.ProfileNum */
static int s_running = -1;     /* mission of the race in progress */
static FeImg s_pic;
static char s_result[160];   /* the last result, for the autotest log */
const char *factory_last_result(void) { return s_result; }
static int s_pic_for = -1;

static int rd16(const uint8_t *p) { return (int16_t)(p[0] | p[1] << 8); }
static int rd32(const uint8_t *p) { return (int)(p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24); }
static const uint8_t *fac(int i) { return s_fac && i >= 0 && i < s_nfac ? s_fac + i * FAC_REC : NULL; }

void factory_init(void) {
    int n = 0;
    s_fac = fe_load_file("nfs5.fac", &n);
    s_nfac = s_fac ? n / FAC_REC : 0;
}

static int is_done(int i) { int16_t *d = career_fac_done(); return d && i >= 0 && i < 40 && d[i]; }
extern int g_at_mission;       /* autotest: force a record */
static int current(void) {     /* 0x51ae80: the first mission not passed (record 0 when all are) */
    if (g_at_mission >= 0 && g_at_mission < s_nfac) return g_at_mission;
    for (int i = 0; i < s_nfac; i++) if (!is_done(i)) return i;
    return 0;
}
static int all_done(void) {    /* 0x51b020 */
    for (int i = 0; i < s_nfac; i++) if (!is_done(i)) return 0;
    return s_nfac > 0;
}
static int factory_mode(void) { return g_race.mode == MODE_FACTORY; }

/* licence level (0x51ae00): -1 before the first mission is passed, 3 when all are, else the level (+8, 1..3) of
   the first mission not passed - 1 */
int factory_licence(void) {
    if (!career_has_profile() || s_nfac <= 0) return -1;
    if (all_done()) return 3;
    if (!is_done(0)) return -1;
    for (int i = 0; i < s_nfac; i++) if (!is_done(i)) return rd16(fac(i) + 8) - 1;
    return 3;
}

/* a festrings/hud.loc text with the player's name for %s */
static void fmt_name(char *o, int n, const char *s) {
    const char *p = strstr(s, "%s");
    if (!p) { snprintf(o, n, "%s", s); return; }
    snprintf(o, n, "%.*s%s%s", (int)(p - s), s, career_player_name(), p + 2);
}

int factory_text(const char *acc, char *o, int n) {
    if (strncmp(acc, "Factory", 7)) return 0;
    const uint8_t *r = fac(current());
    if (!strcmp(acc, "Factory.Data(MISSONDESC)")) { if (r) fmt_name(o, n, fe_str(rd32(r))); return 1; }
    if (!strcmp(acc, "Factory.Data(NARRNAME)")) { if (r) snprintf(o, n, "%s", fe_str(2500 + rd16(r + 0x1e))); return 1; }
    if (!strcmp(acc, "Factory.Data(ENDOFLEVEL)")) {
        const uint8_t *l = fac(s_last >= 0 ? s_last : current());
        if (l) fmt_name(o, n, fe_str(rd32(l + 0xc)));
        return 1;
    }
    if (!strcmp(acc, "Factory.Data(TRACKNAME)")) {
        if (r) snprintf(o, n, "%s", fg_trk_name(career_trk_by_id(rd16(r + 0x20))));
        return 1;
    }
    /* team profiles: strings 3501 + 4 p (name, title, age, description) */
    static const char *pf[4] = {"Factory.Data(profilename)", "Factory.Data(profiletitle)", "Factory.Data(profileage)",
                                "Factory.Data(profiledesc)"};
    for (int k = 0; k < 4; k++)
        if (!strcmp(acc, pf[k])) { snprintf(o, n, "%s", fe_str(0xdad + s_profile * 4 + k)); return 1; }
    if (!strcmp(acc, "FactoryDriver.Car")) {
        if (r) snprintf(o, n, "%s", fg_car_name(career_car_by_id(rd16(r + 0x70))));
        return 1;
    }
    return 0;
}

const char *factory_car3d(const char *acc) {
    if (strcmp(acc, "FactoryDriver.Car")) return NULL;
    const uint8_t *r = fac(current());
    return r ? fg_car_name(career_car_by_id(rd16(r + 0x70))) : NULL;
}

static int s_prize_cat = -1;   /* the prize car of the level just finished */

/* FDPrizeCars.Car: the level just finished, else the current mission's (0x51b050) */
static int prize_cat(void) {
    if (s_prize_cat >= 0) return s_prize_cat;
    const uint8_t *r = fac(current());
    return r ? career_car_by_id(rd16(r + 0x10)) : -1;
}

int factory_car3d_cat(const char *acc, uint32_t *paint) {
    if (!strcmp(acc, "FDPrizeCars.Car")) {
        int cat = prize_cat();
        *paint = cat >= 0 ? fg_car_colour_rgb(cat, 0) : 0;
        return cat;
    }
    if (strcmp(acc, "FactoryDriver.Car")) return -2;
    const uint8_t *r = fac(current());
    if (!r) return -1;
    int cat = career_car_by_id(rd16(r + 0x70));
    const uint8_t *col = r + 0xa0;
    *paint = col[1] | col[2] << 8 | col[3] << 16;
    if (!(col[0] | col[1] | col[2] | col[3])) *paint = fg_car_colour_rgb(cat, 0);
    return cat;
}

int factory_can_race(const char *screen) {
    return factory_mode() && career_has_profile() && !all_done() && !strcmp(screen, "factorydriver");
}

void factory_enter(const char *screen) {
    if (!factory_mode() || strcmp(screen, "factorydriver") || !s_auto) return;
    s_auto = 0;
    int *fl = career_fac_flags();
    if (!fl) return;
    const uint8_t *r = fac(current());
    if (!(*fl & 1)) { *fl |= 1; career_save(); fe_goto("factwelcome"); return; }
    if (r && rd32(r) == 3015 && !(*fl & 2)) { *fl |= 2; career_save(); fe_goto("factfirst"); return; }
    if (!all_done()) fe_goto("missionbrief");
}

/* the factory popups close back to the factorydriver screen (they may be stacked: factwelcome -> missionbrief) */
static void back_to_fd(void) {
    for (int k = 0; k < 8 && strcmp(fe_screen(), "factorydriver"); k++) fe_back(1);
}

int factory_callback(const char *cb) {
    if (!strcmp(cb, "SETTYPEFACTORYDRIVER")) {
        g_race.mode = MODE_FACTORY;
        s_auto = 1;
        if (!career_has_profile()) { career_pick_profile(); return -1; }
        fe_goto("factorydriver");
        return -1;
    }
    if (!factory_mode()) return CB_UNKNOWN;
    const char *scr = fe_screen();
    if (!strcmp(cb, "PROFILEINC")) { s_profile = (s_profile + 1) % 6; return -1; }
    if (!strcmp(cb, "PROFILEDEC")) { s_profile = (s_profile + 5) % 6; return -1; }
    if (!strcmp(cb, "GOBACKMINUSONE") && (!strcmp(scr, "missionbrief") || !strcmp(scr, "missionmap"))) {
        back_to_fd();
        return -1;
    }
    if (!strcmp(cb, "GOBACK") && !strcmp(scr, "levelvictory")) { fe_back(1); fe_goto("levelbadge"); return -1; }
    if (!strcmp(cb, "GOBACK") && (!strcmp(scr, "missionmap") || !strcmp(scr, "teamprofile"))) { fe_back(1); return -1; }
    if (!strcmp(cb, "FDMSGGOBACK")) { fe_back(1); return -1; }   /* levelbadge: back to factoryvictory or the menu */
    if (!strcmp(cb, "ACCEPTPRIZECAR") || !strcmp(cb, "FACTORYDRIVERDONECONFIRM")) {
        int cat = prize_cat();
        if (cb[0] == 'A' && cat >= 0) {
            char msg[96];
            if (career_give_car(cat) == 0)
                snprintf(msg, sizeof(msg), "%s is now in your garage.", fg_car_name(cat));
            else snprintf(msg, sizeof(msg), "Your garage is full.");
            s_prize_cat = -1;
            back_to_fd();
            fe_message(msg);
            return -1;
        }
        return -1;
    }
    return CB_UNKNOWN;
}

/* the mission picture (FEData/Factory/<code>.fsh) and the course map (track centre line) */
int factory_draw_ctl(const FeCtl *c) {
    if (c->type != CT_FACTORYPIC && c->type != CT_FACTORYMAP) return 0;
    int m = current();
    const uint8_t *r = fac(m);
    if (!r) return 1;
    if (c->type == CT_FACTORYPIC) {
        if (s_pic_for != m) {
            fe_img_free(&s_pic);
            char code[8], rel[32];
            memcpy(code, r + 0x3f, 4);
            code[4] = 0;
            for (char *p = code; *p; p++) if (*p >= 'A' && *p <= 'Z') *p += 32;
            snprintf(rel, sizeof(rel), "factory/%s.img", code);
            fe_img_load(&s_pic, rel);
            s_pic_for = m;
        }
        if (s_pic.px) fe_img_draw(&s_pic, c->x, c->y, c->w, c->h, 0xFFFFFFFF);
        return 1;
    }
    /* FACTORYMAP: the course of the mission's scenario (props, gates in sequence; start green, end red) over a
       dark panel, the title and limits in its corner. A plain race (no scenario) shows the text only. */
    static MsMapItem items[200];
    static int nitems = -1, items_for = -1;
    if (items_for != m) {
        items_for = m;
        nitems = 0;
        int sc = rd16(r + 0x24);
        if (sc) {
            char p[320], nm[32];
            snprintf(nm, sizeof(nm), "%s", fg_trk_name(career_trk_by_id(rd16(r + 0x20))));
            for (char *q = nm; *q; q++) if (*q >= 'A' && *q <= 'Z') *q += 32;
            snprintf(p, sizeof(p), "%sdata/tracks/%s_st%d.scn", fg_base(), nm, sc);
            nitems = mission_map(p, items, 200);
            if (nitems < 0) nitems = 0;
        }
    }
    char b[96];
    fe_rect(c->x, c->y, c->w, c->h, 0x80000000);
    if (nitems > 0) {
        float x0 = 1e9f, x1 = -1e9f, z0 = 1e9f, z1 = -1e9f;
        for (int i = 0; i < nitems; i++) {
            const MsMapItem *it = &items[i];
            float xs[3] = {it->x, it->ax, it->bx}, zs[3] = {it->z, it->az, it->bz};
            for (int k = 0; k < (it->trig ? 3 : 1); k++) {
                if (xs[k] < x0) x0 = xs[k];
                if (xs[k] > x1) x1 = xs[k];
                if (zs[k] < z0) z0 = zs[k];
                if (zs[k] > z1) z1 = zs[k];
            }
        }
        /* the map below the title and limits text */
        int top = 32 + 12 * (!!r[0xc1] + !!r[0xc4] + !!r[0xc8] + !!r[0xd0]);
        float mw = c->w - 16.0f, mh = c->h - top - 8.0f, sx = x1 - x0 > 1 ? mw / (x1 - x0) : 1, sz = z1 - z0 > 1 ? mh / (z1 - z0) : 1;
        float sc = sx < sz ? sx : sz;
        float ox = c->x + c->w * 0.5f - (x0 + x1) * 0.5f * sc, oy = c->y + top + mh * 0.5f + (z0 + z1) * 0.5f * sc;
#define MX(v) ((int)(ox + (v) * sc))
#define MY(v) ((int)(oy - (v) * sc))
        /* the course: gate centres in sequence order, from the start */
        int prevx = -1, prevy = 0;
        for (int pass = 0; pass < 3; pass++)
            for (int seq = -1; seq < 64; seq++)
                for (int i = 0; i < nitems; i++) {
                    const MsMapItem *it = &items[i];
                    if (!it->trig || (pass == 0 && it->type != 2) || (pass == 1 && (it->type != 0 || it->seq != seq)) ||
                        (pass == 2 && it->type != 1) || (pass != 1 && seq != -1))
                        continue;
                    int cx = (MX(it->ax) + MX(it->bx)) / 2, cy = (MY(it->az) + MY(it->bz)) / 2;
                    if (prevx >= 0) fe_line(prevx, prevy, cx, cy, 0xC0A0A0A0);
                    prevx = cx; prevy = cy;
                }
        for (int i = 0; i < nitems; i++) {
            const MsMapItem *it = &items[i];
            if (it->trig) {
                uint32_t col = it->type == 2 ? 0xFF00E000 : it->type == 1 ? 0xFF0000FF : 0xFF00D0FF;
                fe_line(MX(it->ax), MY(it->az), MX(it->bx), MY(it->bz), col);
            } else {
                int cone = it->fourcc == ((uint32_t)'C' | 'O' << 8 | 'N' << 16 | (uint32_t)'E' << 24);
                fe_rect(MX(it->x) - 1, MY(it->z) - 1, 2, 2, cone ? 0xFF0080FF : 0xFF909090);
            }
        }
#undef MX
#undef MY
    }
    fe_wrap(4, c->x + 6, c->y + 6, c->w - 12, 30, fe_str(rd32(r) + 1), 0xFF00BBFF);
    int y = c->y + 30;
    if (r[0xc1]) { snprintf(b, sizeof(b), "Time limit: %d:%02d", rd16(r + 0xc2) / 60, rd16(r + 0xc2) % 60); fe_text(4, c->x + 6, y, b, 0xFFFFFFFF, 0); y += 12; }
    if (r[0xc4]) { snprintf(b, sizeof(b), "Damage limit: %d %%", rd16(r + 0xc6)); fe_text(4, c->x + 6, y, b, 0xFFFFFFFF, 0); y += 12; }
    if (r[0xc8] && rd16(r + 0xca) == 0) { snprintf(b, sizeof(b), "Cones allowed: %d", rd16(r + 0xcc)); fe_text(4, c->x + 6, y, b, 0xFFFFFFFF, 0); y += 12; }
    if (r[0xc8] && rd16(r + 0xca) == 1) { snprintf(b, sizeof(b), "Cone penalty: %d s", rd16(r + 0xce)); fe_text(4, c->x + 6, y, b, 0xFFFFFFFF, 0); y += 12; }
    if (r[0xd0]) { snprintf(b, sizeof(b), "Finish in place %d or better", rd16(r + 0xd2)); fe_text(4, c->x + 6, y, b, 0xFFFFFFFF, 0); }
    return 1;
}

int factory_race_setup(CareerRace *cr, int *scene, int *night, int *cops) {
    if (!factory_mode() || !career_has_profile() || all_done()) return -1;
    int m = current();
    const uint8_t *r = fac(m);
    memset(cr, 0, sizeof(*cr));
    cr->track = career_trk_by_id(rd16(r + 0x20));
    if (cr->track < 0) cr->track = 0;
    cr->laps = rd16(r + 0x22) > 0 ? rd16(r + 0x22) : 1;
    cr->direction = 0;
    *scene = rd16(r + 0x24);
    *cops = rd16(r + 0x26) != 0;
    {   /* traffic cars: +0x54 indexes 0x5db448 {0, 2, 4, 8} (race setup 0x4fc5a4; earlier read as weather) */
        static const int dens[4] = {0, 2, 4, 8};
        cr->traffic = dens[rd16(r + 0x54) & 3];
    }
    *night = rd16(r + 0x28) == 2 ? 2 : 0;   /* the original: night = (+0x28 == 2) (0x4fc59a, sete); 1 is day */
    cr->cat[0] = career_car_by_id(rd16(r + 0x70));
    if (cr->cat[0] < 0) cr->cat[0] = 0;
    const uint8_t *col = r + 0xa0;   /* A R G B like the car's paint entries: body colour */
    cr->paint[0] = col[1] | col[2] << 8 | col[3] << 16;
    if (!(col[0] | col[1] | col[2] | col[3])) cr->paint[0] = fg_car_colour_rgb(cr->cat[0], 0);
    else {   /* +0xa4 / +0xa8 stripe colours 1/2, +0xb0 interior colour (the paint entry layout, then the interior) */
        cr->stripe[0][0] = col[5] | col[6] << 8 | col[7] << 16;
        cr->stripe[0][1] = col[9] | col[10] << 8 | col[11] << 16;
        cr->intc[0] = col[17] | col[18] << 8 | col[19] << 16;
        cr->has_stripe[0] = 3;
    }
    cr->driver[0] = -1;
    int np = rd16(r + 0x72);
    for (int k = 0; k < np && k < 20; k++) {
        const uint8_t *p = career_part_by_id(rd16(r + 0x74 + 2 * k));
        if (p) cr->parts[0][cr->nparts[0]++] = p;
    }
    cr->n = 1;
    for (int k = 0; k < 5 && cr->n < 8; k++) {
        int drv = rd16(r + 0xd4 + 4 * k), car = rd16(r + 0xd6 + 4 * k);
        if (!drv && !car) continue;
        cr->driver[cr->n] = career_driver_by_id(drv);
        cr->cat[cr->n] = career_car_by_id(car);
        if (cr->cat[cr->n] < 0) cr->cat[cr->n] = cr->cat[0];
        cr->paint[cr->n] = fg_car_colour_rgb(cr->cat[cr->n], k + 1);
        cr->n++;
    }
    s_running = m;
    return m;
}

void factory_limits(int *tl, int *cl, int *cp) {
    const uint8_t *r = fac(s_running);
    *tl = r && r[0xc1] ? rd16(r + 0xc2) : 0;
    *cl = r && r[0xc8] && rd16(r + 0xca) == 0 ? rd16(r + 0xcc) : -1;
    *cp = r && r[0xc8] && rd16(r + 0xca) == 1 ? rd16(r + 0xce) : 0;
}

/* 0x429390 */
void factory_race_done(int finished, int place, float t, int cones, const float zone[10]) {
    int m = s_running;
    s_running = -1;
    const uint8_t *r = fac(m);
    if (!r) return;
    if (!finished) { fe_message("The mission was abandoned."); return; }
    int pass = 1;
    if (r[0xd0]) pass = place <= rd16(r + 0xd2);
    else {
        int t64 = (int)(t * 64.0f);
        if (r[0xc1] && t64 != 0) {
            if (r[0xc8] && rd16(r + 0xca) == 1) t64 += cones * rd16(r + 0xce) * 64;
            if (rd16(r + 0xc2) * 64 < t64) pass = 0;
        }
        if (r[0xc4]) {   /* 0x434fa0: the zones truncated to integers, summed, / 10 */
            int s = 0;
            for (int k = 0; k < 10; k++) s += (int)zone[k];
            if (s / 10 > rd16(r + 0xc6)) pass = 0;
        }
        if (r[0xc8] && rd16(r + 0xca) == 0 && cones > rd16(r + 0xcc)) pass = 0;
    }
    /* a random nonzero PASSID / FAILID */
    int ids[3], nid = 0;
    for (int k = 0; k < 3; k++) { int id = rd32(r + (pass ? 0x58 : 0x64) + 4 * k); if (id) ids[nid++] = id; }
    char msg[512];
    if (nid) fmt_name(msg, sizeof(msg), fe_str(HUD_STR + ids[rand() % nid]));
    else snprintf(msg, sizeof(msg), "%s", pass ? "Mission passed." : "Mission failed.");
    {
        int s = 0;
        for (int k = 0; k < 10; k++) s += (int)zone[k];
        snprintf(s_result, sizeof(s_result), "factory mission=%d pass=%d place=%d t=%.2f cones=%d damage=%d", m, pass, place,
                 t, cones, s / 10);
    }
    int prev_level = rd16(r + 8);
    if (pass) {
        int16_t *d = career_fac_done();
        if (d && m < 40) d[m] = 1;
        career_save();
    }
    s_last = m;
    fe_message(msg);
    if (!pass) return;
    s_prize_cat = career_car_by_id(rd16(r + 0x10));
    if (all_done()) { fe_goto("factoryvictory"); fe_goto("levelvictory"); return; }
    /* 0x51af90: the next mission is on another level and that level's end text was not shown yet */
    int *fl = career_fac_flags();
    if (rd16(fac(current()) + 8) != prev_level && fl && !(*fl & (4 << prev_level))) {
        *fl |= 4 << prev_level;
        career_save();
        if (s_prize_cat >= 0) fe_goto("factoryvictory");
        fe_goto("levelvictory");
    }
}
