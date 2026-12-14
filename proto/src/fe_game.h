/* Game state behind the front end: race setup, catalogues, career (Evolution, Factory Driver, profiles). */
#ifndef FE_GAME_H
#define FE_GAME_H
#include <stdint.h>
#include "fe.h"

enum { MODE_QUICK = 0, MODE_KNOCKOUT, MODE_QUICKKO, MODE_EVOLUTION, MODE_FACTORY, MODE_TESTDRIVE };

typedef struct { int track, direction, traffic, laps; } KoRound;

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
    KoRound ko[8];      /* knockout: track settings per race (Track1..Track8 of the original) */
    int ko_sel;         /* Knockout.TrackNumber: the race being edited */
} FeRace;
extern FeRace g_race;

/* a knockout series in progress: participants (0 = player), each race knocks out the last of them */
typedef struct {
    int active, round, n;
    int cat[8], paint[8], driver[8], name_sid[8];
    int out[8];         /* race in which the participant was knocked out (1 ..), 0 = still in */
    int last_place[8];  /* place in the last race */
} KoSession;
extern KoSession g_ko;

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
int fg_car_style(int i);
int fg_car_has(int cat, const char *acc);   /* Car.ABS/Traction/Roof available on this car */
int fg_car_avail(int i);
int fg_car_year(int i);
int fg_car_price(int i);
int fg_car_colours(int i);
uint32_t fg_car_interior_rgb(int i, int k); /* interior colour option k (GE order) */
int fg_race_number(int interior);   /* OwnedCar interior bits 8..15: race number + 1 -> -1 (none) .. 99 */
extern int g_player_interior;               /* career: the player's interior option (-1 = first) */
extern int g_player_pcode;                  /* career: the owned car's paint code (-1 = from the colour), see fg_livery */
/* livery of catalogue car cat (colours 1..4 for car_make_clut, stripe package): body = rgb; stripe colours from the
   catalogue colour entry whose body colour is rgb (or the paint code's choices), interior colour entry `interior`.
   Paint code (OwnedCar.paint): body entry | (stripe 1 entry + 1) << 8 | (stripe 2 entry + 1) << 16 | package << 24 */
void fg_livery(int cat, uint32_t rgb, int pcode, int interior, uint32_t col[4], int *pkg);
void fg_car3d_hint(int pcode, int interior);   /* career: paint code / interior of the car a 3D control shows */
uint32_t fg_car_stripe_rgb(int cat, int k, int which);   /* which 1/2: stripe colour of colour entry k */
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
void career_name_osk(void);   /* X on the name field: PSP on-screen keyboard */
int career_list(const char *acc, int i, char *o, int n);
int career_list_sel(const char *acc, int set);
float career_value(const char *acc);
int career_enabled(const FeCtl *c);
void career_enter(const char *screen);
int career_can_race(const char *screen);
int career_callback(const char *cb);
int career_autoload(const char *name);
void career_startup(void);
int career_era_index(void);   /* 1..3 (Evolution era), 0 = none */   /* game start: player list before the main menu */
const char *fg_base(void);               /* the program's folder ("ms0:/.../") */
int career_give_car(int cat);            /* prize car into the profile's garage (0 = ok) */   /* autotest `profile <name>` */
void career_draw_ctl(const FeCtl *c, int focused);
void career_draw_screen(const char *screen);
int career_goto(const char *dest);
const char *career_car3d(const char *acc);
int career_car3d_cat(const char *acc, uint32_t *paint);   /* -2 = not this control */
int career_dealer_row(const char *acc, int *idx, int *n);   /* dealer room row position, 0 = not a dealer list */
int career_colour(const char *acc, uint32_t *rgb);          /* a goto button without callback; -1 = stay */
const char *career_player_name(void);
int career_driver_sid(int idx);
/* an Evolution race: participants (0 = player) with nfs5.car index, paint (GE RGB), driver record (-1 random) */
typedef struct {
    int track, direction, laps, n;
    int cat[8], driver[8];
    uint32_t paint[8];
    uint32_t stripe[8][2];         /* stripe colours 1/2 per participant when has_stripe & 1 */
    uint32_t intc[8];              /* interior colour when has_stripe & 2 */
    uint8_t has_stripe[8];
    float zone[10];     /* the player's car damage carried over */
    const uint8_t *parts[8][20];   /* installed parts per participant (nfs5.prt records) */
    int nparts[8];
    float part_dmg[20];            /* the player's part damage (0..100) */
    const float *tune;             /* the player's car setup (tune.c order), NULL = defaults */
    int traffic;                   /* traffic cars (absolute count, as the original's race setup 0x4fc0b0 output) */
    int ntcat, tcat[8];            /* traffic models (catalogue indices), 0 = the default eas/eden mix */
} CareerRace;
int career_race_setup(CareerRace *cr);
int career_testdrive_setup(CareerRace *cr);   /* -1 = no test drive pending */      /* -1 = no career race pending */
void career_race_done(const int *place, int n, const float zone[10], const float part_dmg[20], float km);
int fg_car_owned(int car);
int fg_trk_unlocked(int trk);
int record_time(int trk, int direction);    /* best race time (1/64 s), 0 = none */
void record_submit(int trk, int direction, int t64, const char *name, const char *car);
int record_entry(int trk, int direction, int k, char *name, char *car);   /* k 0..7, returns the time */
/* showcase.c */
void showcase_set(int cat);
int showcase_text(const char *acc, char *o, int n);
int showcase_draw_ctl(const FeCtl *c);
int career_showcase_cat(const char *which);   /* DEALERCAR / USEDCAR / OWNEDCAR -> nfs5.car index, -1 */
void *fg_load(const char *rel, int *n);       /* data/fe/<rel>, malloc'd */
int compare_text(const char *acc, char *o, int n);   /* car compare (showcase.c) */
float compare_value(const char *acc);
int compare_step(const char *acc, int d);
const char *compare_car3d(const char *acc);
int compare_car3d_cat(const char *acc);
/* tune.c: car setup values (FDownForce, RDownForce, BrakeBias, RideHeight, Suspension, SteeringToe, ShockRate,
   FTirePressure, RTirePressure) */
#define TUNE_N 17   /* + Gear0..Gear7 */
void tune_default(float *t);
int tune_text(const char *acc, char *o, int n);
float tune_value(const char *acc);
int tune_step(const char *acc, int d);
int tune_callback(const char *cb);
float *career_tune(void);   /* the selected owned car's setup, NULL without one */
void career_save(void);
/* chronicle.c */
int chronicle_text(const char *acc, char *o, int n);
int chronicle_step(const char *acc, int d);
int chronicle_callback(const char *cb);
int chronicle_draw_ctl(const FeCtl *c, int focused);
int chronicle_family(void);
extern int g_fe_no_movies;   /* RACEMODEL 0x5dba44: 0 race, 1 911, 2 356, 3 924, 4 914 */
int chronicle_enabled(const FeCtl *c);   /* -1 = not ours */
/* options.c */
void options_init(const char *base);
void options_apply(void);
void options_save(void);
int options_text(const char *acc, char *o, int n);
int options_step(const char *acc, int d);
float options_value(const char *acc);
int options_callback(const char *cb);
int options_list(const char *acc, int i, char *o, int n);   /* CD player lists; -1 = not an options list */
int options_list_sel(const char *acc, int set);             /* -2 = not an options list */
extern int g_opt_view;
/* analog stick (port option, Options > controllers > deadzone): steering sensitivity 1..10 (10 = linear as the
   original, lower = flatter around the centre), steering and pedal dead zones in percent */
extern int g_steer_sens, g_steer_dz, g_pedal_dz;
/* the player's four camera slots (Camera.1..4: camera view 0..3 = BumperCam, BumperCam2, TailCam0, TailCam1) */
extern int g_cam_slots[4];
int options_draw_ctl(const FeCtl *c, int focused);
#endif
