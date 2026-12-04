/* Career side of the front end: player profile, track records, unlocks; Evolution and Factory Driver are added
 * here (see CONTENT_PLAN.md). The hooks return "unknown" for everything they do not handle, so fe_game.c falls
 * back to the quick race accessors. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "fe.h"
#include "fe_game.h"

static char s_base[256];

/* track records: best race time per track and direction (1/64 s) */
static int s_record[16][4];

void career_init(const char *base) {
    strncpy(s_base, base, sizeof(s_base) - 1);
    memset(s_record, 0, sizeof(s_record));
}

int record_time(int trk, int direction) {
    if (trk < 0 || trk >= 16) return 0;
    int r = s_record[trk][direction & 3];
    if (r > 0) return r;
    return direction == 0 ? fg_trk_record(trk) : 0;
}

/* a finished race: keeps the best time per track and direction */
void record_submit(int trk, int direction, int t64) {
    if (trk < 0 || trk >= 16 || t64 <= 0) return;
    int *r = &s_record[trk][direction & 3];
    int old = record_time(trk, direction);
    if (old <= 0 || t64 < old) *r = t64;
}

int fg_car_owned(int car) { (void)car; return 0; }
int fg_trk_unlocked(int trk) { (void)trk; return 0; }

int career_text(const char *acc, char *o, int n) { (void)acc; (void)o; (void)n; return 0; }
int career_step(const char *acc, int d) { (void)acc; (void)d; return 0; }
int career_list(const char *acc, int i, char *o, int n) { (void)acc; (void)i; (void)o; (void)n; return 0; }
int career_list_sel(const char *acc, int set) { (void)acc; (void)set; return 0; }
float career_value(const char *acc) { (void)acc; return -1; }
int career_enabled(const FeCtl *c) { (void)c; return 1; }
void career_enter(const char *screen) { (void)screen; }

int career_can_race(const char *screen) {
    (void)screen;
    return g_race.mode == MODE_QUICK || g_race.mode == MODE_KNOCKOUT || g_race.mode == MODE_QUICKKO;
}

int career_callback(const char *cb) {
    if (!strcmp(cb, "SETTYPECAREERMODE") || !strcmp(cb, "SETTYPEFACTORYDRIVER") || !strcmp(cb, "LOADGAMEBUTTON")) {
        fe_message("This mode is not in the PSP port yet.");
        return -1;
    }
    return CB_UNKNOWN;
}

void career_draw_ctl(const FeCtl *c, int focused) { (void)c; (void)focused; }
