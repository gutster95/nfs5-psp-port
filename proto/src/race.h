/* Race session: countdown, laps and lap times on the original node graph, finish, pause menu and race summary
 * (the in-race screens use the game's hud.loc strings, stored in strings.str at HUD_STR + id). */
#ifndef RACE_H
#define RACE_H
#include "game.h"

#define HUD_STR 100000

enum { RS_COUNTDOWN = 0, RS_RACE, RS_DONE };          /* RS_DONE: the player has finished */
enum { RUI_NONE = 0, RUI_PAUSE, RUI_CONFIRM, RUI_SUMMARY };
enum { RACT_NONE = 0, RACT_RESUME, RACT_RESTART, RACT_QUIT };

typedef struct {
    int state, ui, sel;
    float t;                 /* seconds in the current state */
    float clock;             /* race time since the green light */
    int nlaps, loop, ncars;  /* racers 0 .. ncars-1; car 0 = player */
    float p0[MAX_CARS];      /* graph progress at the green light */
    int lap[MAX_CARS];       /* completed laps */
    float lap_t0[MAX_CARS], last[MAX_CARS], best[MAX_CARS], finish[MAX_CARS];
    int fin_order[MAX_CARS], nfin;
    const char *name[MAX_CARS], *car[MAX_CARS];
    int track, direction, recorded;
    int ko_laps;             /* quick knockout: the last car is knocked out each time the leader completes a lap */
    int ko_done;             /* laps already judged */
    int out[MAX_CARS];       /* knock-out order (1 = first out), 0 = still racing */
    int nout;
    int scenario;            /* Factory Driver course: no laps, cars finish at the End trigger (race_finish_car) */
    int title_sid;           /* summary title (hud.loc): 18129 single race, 18175 quick knockout, 18169 knockout */
} Race;

void race_begin(Race *r, int ncars, int nlaps, int loop);
/* call every frame; returns 1 while the cars must stand still (countdown) */
int race_frozen(const Race *r);
void race_update(Race *r, Vehicle *v, float dt);
void race_finish_car(Race *r, Vehicle *v, int i);
int race_position_of(const Race *r, const Vehicle *v, int i);   /* 1 = leading */
int race_input(Race *r, unsigned pressed);                      /* pause/summary menus: RACT_ action */
void race_draw(const Race *r, const Vehicle *v);                /* countdown, lap info, menus (2D) */
#endif
