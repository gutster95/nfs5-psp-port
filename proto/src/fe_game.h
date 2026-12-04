/* Game state behind the front end: race setup, catalogues, career (Evolution, Factory Driver, profiles). */
#ifndef FE_GAME_H
#define FE_GAME_H
#include <stdint.h>
#include "fe.h"

enum { MODE_QUICK = 0, MODE_KNOCKOUT, MODE_QUICKKO, MODE_EVOLUTION, MODE_FACTORY, MODE_TESTDRIVE };

typedef struct {
    int mode;
    int track;          /* nfs5.trk index */
    int direction;      /* 0 forward, 1 backward, 2 forward/mirrored, 3 backward/mirrored */
    int traffic;        /* 0 none, 1 light, 2 medium, 3 heavy */
    int laps;           /* 1..8 */
    int opponents;      /* quick race 0..7 */
    int ko_opponents;   /* knockout 1..7 */
    int opp_mode;       /* OpponentCar.Car: 0 same car, 1 same era, 2 same class, 3 same era/class, 4 random */
    int car;            /* nfs5.car index of the player's car */
    int colour;         /* paint option of that car */
    int difficulty;     /* 0 beginner, 1 advanced, 2 expert */
    int damage, traction, abs, roof, manual;
} FeRace;
extern FeRace g_race;

/* catalogue access (fe_game.c) */
int fg_init(const char *base);
void fg_pick_opponents(int n, int *cars, int *paints);
void fg_seed(uint32_t s);
const uint8_t *fg_car(int i);
const uint8_t *fg_trk(int i);
int fg_ncars(void);
int fg_ntrks(void);
const char *fg_car_name(int i);
const char *fg_car_model(int i);
const char *fg_car_sim(int i);
int fg_car_kind(int i);
int fg_car_avail(int i);
int fg_car_year(int i);
int fg_car_price(int i);
int fg_car_colours(int i);
uint32_t fg_car_colour_rgb(int i, int k);   /* body colour of paint option k, GE order (R | G << 8 | B << 16) */
const char *fg_trk_name(int i);
int fg_trk_title(int i);
int fg_trk_unlock(int i);
int fg_trk_circuit(int i);
int fg_trk_difficulty(int i);
int fg_trk_record(int i);
const char *fg_trk_holder(int i);

/* career.c: profile, Evolution, Factory Driver, records; hooks for the accessors */
#define CB_UNKNOWN (-1000)
void career_init(const char *base);
int career_text(const char *acc, char *o, int n);
int career_step(const char *acc, int d);
int career_list(const char *acc, int i, char *o, int n);
int career_list_sel(const char *acc, int set);
float career_value(const char *acc);
int career_enabled(const FeCtl *c);
void career_enter(const char *screen);
int career_can_race(const char *screen);
int career_callback(const char *cb);
void career_draw_ctl(const FeCtl *c, int focused);
int fg_car_owned(int car);
int fg_trk_unlocked(int trk);
int record_time(int trk, int direction);    /* best race time (1/64 s), 0 = none */
void record_submit(int trk, int direction, int t64);
#endif
