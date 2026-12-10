/* Race session (see race.h). Laps count on the original node graph (OaCar.progress = laps + lap fraction, as the
 * original ranks the cars); a car that finishes gets the original's finished state (field_b50 = 2: the AI brakes
 * to a stop). Point-to-point tracks finish at the end of the centre line (Vehicle.laps). */
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <pspctrl.h>
#include "race.h"
#include "fe.h"
#include "fe_game.h"

#define F10 0
#define F11 1
#define F14 2
#define F24 3
#define F7 4
#define F8 5
#define RED 0xFF0000BCu      /* GOTOBUTTON maincolor 0xFFBC0000 (GE byte order) */
#define HOVER 0xFF00BBFFu    /* hovercolor 0xffffBB00 */
#define COUNTDOWN 3.0f

static const char *hs(int id) { return fe_str(HUD_STR + id); }

void race_begin(Race *r, int ncars, int nlaps, int loop) {
    memset(r, 0, sizeof(*r));
    r->ncars = ncars;
    r->nlaps = loop ? (nlaps < 1 ? 1 : nlaps) : 1;
    r->loop = loop;
    r->title_sid = 18129;
}

static void knock_out(Race *r, Vehicle *v, int i) {
    r->out[i] = ++r->nout;
    v[i].out = 1;
    if (i == 0 && r->state != RS_DONE) { r->state = RS_DONE; r->t = 0; }
}

int race_frozen(const Race *r) {
    return r->state == RS_COUNTDOWN || r->ui == RUI_PAUSE || r->ui == RUI_CONFIRM || r->ui == RUI_REPLAY;
}

static float progress(const Vehicle *v) { return g_oai.nnodes ? v->oa.progress : v->progress; }

/* completed laps: line crossings since the green light; a grid behind the line (lap fraction > 0.5) crosses it
   once at the start */
static int laps_done(const Race *r, const Vehicle *v, int i) {
    if (!r->loop) return v->laps > 0 ? 1 : 0;
    float p0 = r->p0[i];
    int c = (int)floorf(progress(v)) - (int)floorf(p0);
    if (p0 - floorf(p0) > 0.5f) c--;
    return c < 0 ? 0 : c;
}

/* announcer at the player's lap line (approximation: the original's choice among the clips of a class is not
   decoded). Final lap: Phrase_kFinalLap (6 clips); a new best lap: Phrase_kBestLap; else Phrase_kLap, three sets of
   eight ("your 2nd lap", "2nd lap", "lap 2") for laps 1..8, the set picked at random */
static unsigned s_say_rng = 12345u;
static int say_rand(int n) { s_say_rng = s_say_rng * 1103515245u + 12345u; return n > 0 ? (int)((s_say_rng >> 16) % (unsigned)n) : 0; }

static void announce_lap(const Race *r, int done, int best) {
    if (done == r->nlaps - 1) speech_say("finallap", say_rand(speech_phrase_count("finallap")));
    else if (best) speech_say("bestlap", say_rand(speech_phrase_count("bestlap")));
    else if (done < 8) speech_say("lap", say_rand(3) * 8 + done);
}

void race_update(Race *r, Vehicle *v, float dt) {
    if (r->ui == RUI_PAUSE || r->ui == RUI_CONFIRM || r->ui == RUI_REPLAY) return;
    float t0 = r->t;
    r->t += dt;
    if (r->state == RS_COUNTDOWN) {
        /* announcer (Phrase_kCountdown: "3", "2", "1", "go") with the digits */
        for (int k = 0; k < 3; k++)
            if (t0 <= (float)k && r->t > (float)k) speech_say("countdown", k);
        if (r->t >= COUNTDOWN) {
            speech_say("countdown", 3);
            r->state = RS_RACE;
            r->t = 0;
            for (int i = 0; i < r->ncars; i++) {
                r->p0[i] = progress(&v[i]);
                v[i].laps = 0;
            }
        }
        return;
    }
    r->clock += dt;
    for (int i = 0; i < r->ncars && !r->scenario; i++) {
        if (r->finish[i] > 0 || r->out[i]) continue;
        int l = laps_done(r, &v[i], i);
        if (l > r->lap[i]) {
            float lt = r->clock - r->lap_t0[i];
            r->last[i] = lt;
            int best = r->best[i] > 0 && lt < r->best[i];
            if (r->best[i] <= 0 || lt < r->best[i]) r->best[i] = lt;
            r->lap_t0[i] = r->clock;
            r->lap[i] = l;
            if (i == 0 && l < r->nlaps) announce_lap(r, l, best);
            if (l >= r->nlaps) race_finish_car(r, v, i);
        }
    }
    /* quick knockout: each lap of the leader knocks out the last car still racing */
    if (r->ko_laps) {
        int lead = 0, nact = 0;
        for (int i = 0; i < r->ncars; i++) {
            if (r->out[i]) continue;
            if (r->lap[i] > lead) lead = r->lap[i];
            if (r->finish[i] <= 0) nact++;
        }
        while (r->ko_done < lead && r->ko_done < r->nlaps) {
            r->ko_done++;
            int last = -1;
            float lp = 1e30f;
            for (int i = 0; i < r->ncars; i++)
                if (!r->out[i] && r->finish[i] <= 0 && progress(&v[i]) < lp) { lp = progress(&v[i]); last = i; }
            if (last >= 0 && nact > 0) { knock_out(r, v, last); nact--; }
        }
    }
    if (r->state == RS_DONE && r->ui == RUI_NONE && r->t > 2.5f) { r->ui = RUI_SUMMARY; r->sel = 0; }
}

void race_finish_car(Race *r, Vehicle *v, int i) {
    if (r->finish[i] > 0 || r->state == RS_COUNTDOWN) return;
    r->finish[i] = r->clock;
    r->fin_order[r->nfin++] = i;
    v[i].oc.field_b50 = 2;      /* finished: brakes to a stop */
    v[i].finished = 1;
    if (i == 0) {
        r->state = RS_DONE;
        r->t = 0;
        /* Phrase_kRacePlacing: "you won the race" / "you placed Nth" (2nd..8th) / "you placed last" */
        int place = r->nfin, n = r->ncars;
        if (!r->scenario) speech_say("raceplacing", place == 1 ? 0 : (place == n && n > 2) ? 9 : place <= 8 ? place : 9);
    }
}

int race_position_of(const Race *r, const Vehicle *v, int i) {
    for (int k = 0; k < r->nfin; k++) if (r->fin_order[k] == i) return k + 1;
    int active = 0;
    for (int j = 0; j < r->ncars; j++) if (r->finish[j] <= 0 && !r->out[j]) active++;
    if (r->out[i]) return r->nfin + active + (r->nout - r->out[i]) + 1;   /* the last knocked out ranks best */
    /* a strict order (ties and invalid progress broken by the car index), so every place is taken exactly once */
    int pos = r->nfin + 1;
    float pi = progress(&v[i]);
    if (!isfinite(pi)) pi = -1e30f;
    for (int j = 0; j < r->ncars; j++) {
        if (j == i || r->finish[j] > 0 || r->out[j]) continue;
        float pj = progress(&v[j]);
        if (!isfinite(pj)) pj = -1e30f;
        if (pj > pi || (pj == pi && j < i)) pos++;
    }
    return pos;
}

int race_input(Race *r, unsigned pressed) {
    int n = r->ui == RUI_PAUSE ? 3 : r->ui == RUI_SUMMARY ? 4 : r->ui == RUI_CONFIRM ? 2 : 0;
    if (r->ui == RUI_REPLAY) {
        /* replay viewer: TRIANGLE camera, CROSS pause, up/down speed, L/R observe the previous/next car,
           CIRCLE/START back to the summary */
        if (pressed & PSP_CTRL_TRIANGLE) r->rp_cam = (r->rp_cam + 1) % RP_NCAMS;
        if (pressed & PSP_CTRL_CROSS) r->rp_pause ^= 1;
        if ((pressed & PSP_CTRL_UP) && r->rp_speed < 3) r->rp_speed++;
        if ((pressed & PSP_CTRL_DOWN) && r->rp_speed > 0) r->rp_speed--;
        if (pressed & PSP_CTRL_RTRIGGER) r->rp_watch = (r->rp_watch + 1) % r->ncars;
        if (pressed & PSP_CTRL_LTRIGGER) r->rp_watch = (r->rp_watch + r->ncars - 1) % r->ncars;
        if (pressed & (PSP_CTRL_CIRCLE | PSP_CTRL_START)) {
            if (r->rp_only) return RACT_QUIT;
            r->ui = RUI_SUMMARY;
            r->sel = 2;
            return RACT_REPLAYEND;
        }
        return RACT_NONE;
    }
    if (r->ui == RUI_NONE) {
        if (pressed & PSP_CTRL_START) { r->ui = RUI_PAUSE; r->sel = 0; }
        return RACT_NONE;
    }
    if (pressed & PSP_CTRL_UP) r->sel = (r->sel + n - 1) % n;
    if (pressed & PSP_CTRL_DOWN) r->sel = (r->sel + 1) % n;
    if (r->ui == RUI_SUMMARY && (pressed & PSP_CTRL_RIGHT)) r->sel = (r->sel + 1) % 4;
    if (r->ui == RUI_SUMMARY && (pressed & PSP_CTRL_LEFT)) r->sel = (r->sel + 3) % 4;
    int ok = pressed & PSP_CTRL_CROSS, back = pressed & (PSP_CTRL_CIRCLE | PSP_CTRL_START);
    switch (r->ui) {
    case RUI_PAUSE:
        if (back || (ok && r->sel == 0)) { r->ui = RUI_NONE; return RACT_RESUME; }
        if (ok && r->sel == 1) return RACT_RESTART;
        if (ok && r->sel == 2) { r->ui = RUI_CONFIRM; r->sel = 1; }
        break;
    case RUI_CONFIRM:
        if (ok && r->sel == 0) return RACT_QUIT;
        if (back || ok) { r->ui = RUI_PAUSE; r->sel = 2; }
        break;
    case RUI_SUMMARY:
        if (ok) {
            static const int act[4] = {RACT_QUIT, RACT_RESTART, RACT_REPLAY, RACT_SAVEREPLAY};
            return act[r->sel & 3];
        }
        break;
    }
    return RACT_NONE;
}

static void fmt_time(char *o, int n, float t) {
    if (t <= 0) { snprintf(o, n, "--:--.--"); return; }
    int c = (int)(t * 100.0f + 0.5f);
    snprintf(o, n, "%d:%02d.%02d", c / 6000, (c / 100) % 60, c % 100);
}

static void button(int x, int y, int w, const char *s, int focus) {
    fe_rect(x, y, w, 12, focus ? HOVER : RED);
    fe_text(F7, x + w / 2, y + 1, s, focus ? 0xFF000000 : 0xFFFFFFFF, 1);
}

static void menu_box(const char *title, const int *items, int n, int sel, const char *question) {
    int h = 34 + n * 16 + (question ? 16 : 0), y = (SCR_H - h) / 2;
    fe_rect(140, y, 200, h, 0xD0000000);
    fe_rect(140, y, 200, 1, HOVER);
    fe_rect(140, y + h - 1, 200, 1, HOVER);
    fe_text(F11, 150, y + 6, title, 0xFFFFFFFF, 0);
    y += 26;
    if (question) { fe_text(F7, 240, y, question, 0xFFFFFFFF, 1); y += 16; }
    for (int i = 0; i < n; i++) button(180, y + i * 16, 120, hs(items[i]), i == sel);
}

static void summary(const Race *r, const Vehicle *v) {
    fe_rect(0, 0, SCR_W, SCR_H, 0xB0000000);
    fe_text(F14, 8, 6, hs(18130), 0xFFFFFFFF, 0);              /* Race Summary */
    fe_text(F8, SCR_W - 8, 10, hs(r->title_sid), 0xFF00BBFF, 2);   /* Single Race / (Quick) Knockout */
    static const int col[] = {14, 52, 150, 340, 410};
    int y = 34;
    fe_text(F7, col[1], y, hs(18111), 0xFF00BBFF, 0);
    fe_text(F7, col[2], y, hs(18112), 0xFF00BBFF, 0);
    fe_text(F7, col[3], y, hs(18113), 0xFF00BBFF, 0);
    fe_text(F7, col[4], y, hs(18114), 0xFF00BBFF, 0);
    fe_rect(10, y + 11, SCR_W - 20, 1, 0x80FFFFFF);
    y += 16;
    int order[MAX_CARS];
    for (int i = 0; i < MAX_CARS; i++) order[i] = i;
    for (int i = 0; i < r->ncars; i++) {
        int p = race_position_of(r, v, i);
        if (p >= 1 && p <= r->ncars) order[p - 1] = i;
    }
    for (int p = 0; p < r->ncars; p++) {
        int i = order[p];
        uint32_t c = i == 0 ? 0xFF00BBFF : 0xFFFFFFFF;
        char t[24], b[24];
        fe_text(F8, col[0], y, hs(18116 + (p < 8 ? p : 7)), c, 0);
        fe_text(F8, col[1], y, r->name[i] ? r->name[i] : "", c, 0);
        fe_text(F7, col[2], y + 1, r->car[i] ? r->car[i] : "", c, 0);
        fmt_time(b, sizeof(b), r->best[i]);
        fe_text(F8, col[3], y, b, c, 0);
        if (r->out[i]) snprintf(t, sizeof(t), "%s", hs(18169));   /* Knockout */
        else if (r->finish[i] > 0) fmt_time(t, sizeof(t), r->finish[i]);
        else snprintf(t, sizeof(t), "%s", hs(18191));         /* DNF (still driving) */
        fe_text(F8, col[4], y, t, c, 0);
        y += 18;
    }
    /* continue, race again, view replay, save replay */
    static const int items[4] = {18108, 18109, 18102, 18152};
    for (int k = 0; k < 4; k++) button(15 + k * 115, SCR_H - 24, 105, hs(items[k]), r->sel == k);
    if (r->rp_msg) fe_text(F7, SCR_W / 2, SCR_H - 38, r->rp_msg, 0xFF00BBFF, 1);
}

const float g_rp_speeds[4] = {0.25f, 0.5f, 1.0f, 2.0f};

/* replay viewer: watched car, time, and the controls with the original's labels (camera, pause, speed,
   observe next/previous car) */
static void replay_overlay(const Race *r) {
    char s[96], t[24], l[24];
    fe_rect(0, 0, SCR_W, 18, 0x90000000);
    int w = r->rp_watch;
    snprintf(s, sizeof(s), "%s - %s", r->name[w] ? r->name[w] : "", r->car[w] ? r->car[w] : "");
    fe_text(F8, 8, 4, s, 0xFFFFFFFF, 0);
    fmt_time(t, sizeof(t), r->rp_t);
    fmt_time(l, sizeof(l), r->rp_len);
    snprintf(s, sizeof(s), "%s / %s  x%g%s", t, l, (double)g_rp_speeds[r->rp_speed & 3], r->rp_pause ? "  ||" : "");
    fe_text(F8, SCR_W - 8, 4, s, 0xFF00BBFF, 2);
    fe_rect(0, SCR_H - 24, SCR_W, 24, 0x90000000);
    snprintf(s, sizeof(s), "TRIANGLE %s     X %s     UP/DOWN %s     O %s", hs(18147), hs(18149), hs(18150), hs(18106));
    fe_text(F7, SCR_W / 2, SCR_H - 22, s, 0xFFFFFFFF, 1);
    snprintf(s, sizeof(s), "R %s     L %s", hs(18163), hs(18164));
    fe_text(F7, SCR_W / 2, SCR_H - 11, s, 0xFFFFFFFF, 1);
}

void race_draw(const Race *r, const Vehicle *v) {
    fe_begin2d();
    if (r->ui == RUI_REPLAY) { replay_overlay(r); fe_end2d(); return; }
    if (r->state == RS_COUNTDOWN) {
        hud_countdown(COUNTDOWN - r->t);   /* the original 3-2-1 digits (DashHud/321go*) */
    }
    /* lap: current / total, last and best lap, top right */
    if (r->ui != RUI_SUMMARY) {
        char s[48], t[24];
        int l = r->lap[0] + 1 > r->nlaps ? r->nlaps : r->lap[0] + 1;
        if (r->loop && !r->scenario) {
            snprintf(s, sizeof(s), "%s %d/%d", hs(19), l, r->nlaps);
            fe_text(F10, SCR_W - 8, 6, s, 0xFFFFFFFF, 2);
            if (r->last[0] > 0) {
                fmt_time(t, sizeof(t), r->last[0]);
                snprintf(s, sizeof(s), "%s %s", hs(24), t);
                fe_text(F7, SCR_W - 8, 22, s, 0xFFFFFFFF, 2);
                fmt_time(t, sizeof(t), r->best[0]);
                snprintf(s, sizeof(s), "%s %s", hs(23), t);
                fe_text(F7, SCR_W - 8, 32, s, 0xFF00BBFF, 2);
            }
        }
        if (r->state == RS_DONE && r->ncars > 1) {   /* the place digit is drawn by the HUD (congrats art); its ordinal below */
            snprintf(s, sizeof(s), "%s", hs(18116 + race_position_of(r, v, 0) - 1));
            fe_text(F14, SCR_W / 2, SCR_H / 2 + 2, s, 0xFF00BBFF, 1);
        }
    }
    static const int pause_items[] = {18108, 18148, 18110}, yesno[] = {18141, 18142};
    if (r->ui == RUI_PAUSE) menu_box(hs(18128), pause_items, 3, r->sel, NULL);
    else if (r->ui == RUI_CONFIRM) menu_box(hs(18174), yesno, 2, r->sel, hs(18171));
    else if (r->ui == RUI_SUMMARY) summary(r, v);
    fe_end2d();
}
