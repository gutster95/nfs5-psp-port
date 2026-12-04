/* Game layer: road collision, vehicle physics, AI drivers, engine audio, HUD. Runs on the main CPU. */
#ifndef GAME_H
#define GAME_H
#include "engine.h"

/* ---- road collision (collide.c) ---- */
typedef struct { float x0, z0, x1, z1, y0, y1; } WallSeg;   /* wall: xz segment and its height range */
typedef struct {
    float x0, z0, inv_cell;         /* grid origin and 1 / cell size */
    int nx, nz;
    uint32_t *cell_start;           /* nx*nz + 1 offsets into tri_idx */
    uint32_t *tri_idx;              /* ground triangle = index of its first vertex / 3, bit 31 = off-road */
    uint32_t *wall_start, *wall_idx;   /* per cell: wall segment indices */
    WallSeg *walls;
    int nground, nwalls;
    const Vert *verts;
    float *slice_vmax;              /* per path slice: speed limit from the curvature ahead (m/s, mu = 1) */
    float *slice_len;               /* metres between slice i and i+1 */
    int loop;                       /* path end joins its start */
    int ntris;
    int bytes;
} RoadGrid;

int road_build(RoadGrid *g, const Track *t);
void road_free(RoadGrid *g);
/* ground below (x, y_probe, z): highest ground triangle not more than 1.5 m above y_probe (the road wins when
   within 0.3 m). Returns 1 with height, normal and surface (0 road, 1 off-road; surf may be 0), 0 = no ground. */
int road_ground(const RoadGrid *g, float x, float y_probe, float z, float *h, float *n, int *surf);
/* deepest wall segment overlapping the circle (x, z, r) within the height range ylo..yhi:
   returns 1 with the push-out direction (from the wall to the circle centre) and the penetration */
int road_wall(const RoadGrid *g, float x, float z, float r, float ylo, float yhi, float *nx, float *nz, float *pen);
/* first wall crossed by the line a -> b (xyz; walls whose height range overlaps the line's): 0..1, 1 = free */
float road_ray(const RoadGrid *g, const float *a, const float *b);
/* advance/retreat a path index so that it is the slice nearest to (x, z); returns lateral offset (left +) */
float path_track(const Track *t, int *idx, float x, float z, float *frac);

/* ---- vehicle physics (physics.c) ---- */
typedef struct {
    char name[40];
    float mass, wheelbase, cg_front;     /* cg_front: share of the weight on the front axle */
    int ngears;
    float gear[8], reverse, final_drive;
    float torque[21];                    /* N*m at 0, 500, 1000 ... rpm */
    int ntorque;
    float redline, top_speed;            /* rpm, m/s */
    float front_drive;                   /* share of drive torque on the front axle (0 = RWD) */
    float tyre_r;                        /* m */
    /* derived */
    float max_power, drag_k, brake_torque, iz, grip;
} CarParams;

typedef struct {
    float x, z;            /* body frame: x left, z forward (model space) */
    float hub_y, radius;   /* hub height above the model's ground plane, visual tyre radius */
} WheelGeo;

typedef struct {
    /* inputs */
    float steer_in, throttle, brake;     /* steer -1..1 (+ = left) */
    /* state */
    float px, py, pz, vx, vy, vz;        /* world */
    float yaw, yaw_rate, pitch, pitch_rate, roll, roll_rate;
    float steer;                         /* front wheel angle, rad */
    float w[4], spin[4], comp[4], ground_h[4];   /* wheel angular velocity, roll angle, spring travel, last ground */
    int on_road[4];                      /* wheel has ground below */
    int surf[4];                         /* 0 road, 1 off-road */
    int gear;                            /* 1..ngears, -1 reverse */
    float rpm, shift_timer, gear_time;   /* gear_time: seconds since the last shift */
    float speed;                         /* forward speed, m/s */
    float slip;                          /* 0..1 tyre slip amount (audio) */
    int path_idx;                        /* nearest centre-line slice */
    float lat, path_frac;
    int laps;
    float progress;                      /* laps * npath + slice + frac */
    float stuck_time, wall_time;
    int dir;                             /* traffic: -1 drives against the centre-line direction */
    float hit[4];                        /* impacts since the last read: velocity change (m/s) at the front, rear,
                                            left, right (collected by the physics, consumed by the damage model) */
    const CarParams *p;
    WheelGeo wg[4];
} Vehicle;

void car_params_load(CarParams *p, const char *sim_path);
void car_wheels_from_model(const CarModel *m, WheelGeo *wg);
void vehicle_place(Vehicle *v, const Track *t, const RoadGrid *g, int slice, float lat);
/* one fixed step for all cars (physics, road contact, walls, car-car collisions) */
extern int g_upshifts, g_downshifts, g_hunts;   /* gearbox statistics (bench) */
void vehicles_step(Vehicle *v, int n, const Track *t, const RoadGrid *g, float h);
/* model matrix of the body and the four wheel matrices (column major) */
void vehicle_matrices(const Vehicle *v, float *body, float wheel[4][16]);

/* ---- damage (damage.c): the game's dented vertices blended in per zone (front, rear, left, right) ---- */
typedef struct {
    float zone[4];         /* 0 .. 1 */
    Vert *buf;             /* deformed LOD 0/1 vertices, allocated on the first hit */
    int dirty;             /* 2 = new hit (restart the pass), 1 = pass in progress */
    uint32_t cursor;       /* next vertex of the current pass */
    int ready;             /* buf holds a complete pass */
} CarDamage;
void damage_hit(CarDamage *d, float hit[4]);                 /* consumes Vehicle.hit */
/* rebuilds up to `budget` vertices; returns vertices done, *done = 1 when a pass completed */
int damage_update(CarDamage *d, const CarModel *m, int budget, int *done);
#define damage_verts(d) ((d)->ready ? (const Vert *)(d)->buf : (const Vert *)0)
void damage_free(CarDamage *d);

/* ---- AI (ai.c) ---- */
typedef struct {
    float lane;            /* preferred lateral offset */
    float skill;           /* 0.85 .. 1.0 of the grip limit */
    float cruise;          /* traffic: cruising speed, m/s */
    float lane_now;
} AiDriver;
void ai_drive(AiDriver *ai, Vehicle *v, int self, int n, const Track *t, const RoadGrid *g, float dt);
/* traffic: keeps its lane (right-hand traffic in either direction) at a cruising speed, follows the car ahead */
void traffic_drive(AiDriver *ai, Vehicle *v, int self, int n, const Track *t, const RoadGrid *g, float dt);

/* ---- audio (audio.c) ---- */
int audio_start(void);
void audio_stop(void);
/* engine sound bank (data/sound/<bank>.snd); returns a bank handle (same name -> same handle) or < 0 */
int audio_bank_load(const char *path, const char *name);
void audio_banks_free(void);
int audio_banks_bytes(void);
/* per car: bank handle, mode (0 player exterior, 1 opponent, 2 cockpit), engine rpm, redline rpm,
   throttle 0..1, volume 0..1 (distance), pan -1..1, tyre squeal 0..1 */
void audio_set_voice(int i, int bank, int mode, float rpm, float redline, float load, float vol, float pan,
                     float squeal);
void audio_set_voices(int n);
void audio_set_scrape(int i, float scrape);                  /* wall scrape loop 0..1 */
int audio_sfx_load(const char *path);                        /* data/sound/sfx.snd; returns samples or < 0 */
void audio_sfx_impact(float strength, float vol, float pan); /* one-shot crash sound */
float audio_cpu_ms(void);   /* average main-CPU time of the mixer per 11.6 ms block */
float audio_streams(void);  /* average number of resampled sample streams per block */

/* ---- music (music.c): the game's music streams, decoded by a streaming thread ---- */
typedef struct {
    float dec_ms, io_ms;   /* main-CPU time per 11.6 ms of output: EA-XA decoding, memory stick reads */
    int underruns, reads;
} MusicStats;
int music_init(const char *base);              /* reads data/music/list.txt, starts the thread; returns tracks */
void music_play(const char *kind);             /* next track whose id starts with kind ("game", "menu"); "" = stop */
void music_set_volume(float v);
const char *music_track(void);
void music_mix(int32_t *acc, int n, int out_rate);   /* audio thread */
void music_stats(MusicStats *st, int reset);

/* ---- HUD (hud.c): GE commands added to the frame's main list ---- */
typedef struct {
    float speed_kmh, rpm01, redline_rpm, rpm;
    int gear, position, ncars, lap;
    float race_time;
} HudInfo;
void hud_draw(const HudInfo *h);

#endif
