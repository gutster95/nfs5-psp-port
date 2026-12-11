/* Factory Driver scenarios: GameData/Track/<track>_st<n>.scn (copied to data/tracks by convert.py).
 * GEOM elements are placed as instances of the track's library props (group flag 0x10, FourCC in the pad word);
 * TRIGGER elements form the course: the type 2 trigger is the start (car pose), type 0 waypoints are passed in
 * sequence order, type 1 ends the run (original predicate 0x4704e0, see mission.c). */
#ifndef MISSION_H
#define MISSION_H
#include "game.h"

#define MS_MAX_TRIG 48
#define MS_MAX_INST 160

typedef struct {
    int type, shape, seq, link;      /* link: element index (all element kinds, file order), -1 none */
    float width, vmin, vmax;
    float pos[3], a[3], b[3];        /* original world */
    float vdir[3], fdir[3];          /* final line: velocity direction / heading constraint (0 = none) */
} MsTrig;

typedef struct {
    int group;                       /* instance group in the track */
    int elem;                        /* element index in the file */
    uint32_t fourcc;
    int cone, arrow;
    float pos[3], pos0[3], m[3][3], scale;   /* original world */
    /* knocked cone (approximation, see mission.c): velocity, tip axis and angle */
    int hit;
    int smk;                         /* cone as a smackable of g_oworld (-1: the approximation below) */
    float off[3];                    /* box centre in the instance frame */
    uint32_t smk_ver;
    float vel[3], tip_axis[3], tip, t;
    uint32_t tmpl_first, nverts, first;
} MsInst;

typedef struct {
    int active;
    int ntrig, ninst;
    MsTrig trig[MS_MAX_TRIG];
    MsInst inst[MS_MAX_INST];
    int start;                       /* type 2 trigger, -1 none */
    int seq[MAX_CARS];               /* next sequence number per car (car+0xb58) */
    int done[MAX_CARS];              /* End trigger passed */
    int shown;                       /* instance of the visible arrow, -1 none */
    int cones;                       /* cones knocked by the player */
} Mission;

extern Mission g_ms;

/* course map of a scenario without a track (front end): props and triggers in original world x/z */
typedef struct { int trig, type, seq; uint32_t fourcc; float x, z, ax, az, bx, bz; } MsMapItem;
int mission_map(const char *scn_path, MsMapItem *items, int max);   /* returns the item count, < 0 error */

/* loads the scenario into the freshly loaded track (adds instance groups); 0 = ok */
int mission_load(Mission *m, Track *t, const char *scn_path);
void mission_clear(Mission *m);
/* start pose of the player (original world: position and forward); 0 = the scenario has no start */
int mission_start_pose(const Mission *m, float pos[3], float fwd[3]);
/* after the collision world is loaded: the cones become smackables of it (original object cars) */
void mission_attach_smacks(Mission *m, Track *t, OWorld *w);
/* after the cars were placed: sequences, arrows, cones back up */
void mission_reset(Mission *m, Track *t);
/* per frame: triggers for racers 0..n-1, cones; returns a bit mask of the cars that passed their End trigger now */
unsigned mission_update(Mission *m, Track *t, Vehicle *v, int n, float dt);
/* the next trigger's centre for a car (test autopilot) */
int mission_target(const Mission *m, int car, float tgt[3]);
#endif
