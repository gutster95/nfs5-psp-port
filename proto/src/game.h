/* Game layer: road collision, vehicle physics, AI drivers, engine audio, HUD. Runs on the main CPU. */
#ifndef GAME_H
#define GAME_H
#include "engine.h"

/* ---- road collision (collide.c) ---- */
typedef struct {
    float x0, z0, inv_cell;         /* grid origin and 1 / cell size */
    int nx, nz;
    uint32_t *cell_start;           /* nx*nz + 1 offsets into tri_idx */
    uint32_t *tri_idx;              /* road triangle = index of its first vertex / 3 */
    const Vert *verts;
    float *slice_vmax;              /* per path slice: speed limit from the curvature ahead (m/s, mu = 1) */
    float *slice_len;               /* metres between slice i and i+1 */
    int loop;                       /* path end joins its start */
    int ntris;
    int bytes;
} RoadGrid;

int road_build(RoadGrid *g, const Track *t);
void road_free(RoadGrid *g);
/* ground below (x, y_probe, z): highest road triangle not more than 1.5 m above y_probe.
   Returns 1 with height and normal, 0 off the road. */
int road_ground(const RoadGrid *g, float x, float y_probe, float z, float *h, float *n);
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
    int on_road[4];
    int gear;                            /* 1..ngears, -1 reverse */
    float rpm, shift_timer;
    float speed;                         /* forward speed, m/s */
    float slip;                          /* 0..1 tyre slip amount (audio) */
    int path_idx;                        /* nearest centre-line slice */
    float lat, path_frac;
    int laps;
    float progress;                      /* laps * npath + slice + frac */
    float stuck_time, wall_time;
    const CarParams *p;
    WheelGeo wg[4];
} Vehicle;

void car_params_load(CarParams *p, const char *sim_path);
void car_wheels_from_model(const CarModel *m, WheelGeo *wg);
void vehicle_place(Vehicle *v, const Track *t, const RoadGrid *g, int slice, float lat);
/* one fixed step for all cars (physics, road contact, walls, car-car collisions) */
void vehicles_step(Vehicle *v, int n, const Track *t, const RoadGrid *g, float h);
/* model matrix of the body and the four wheel matrices (column major) */
void vehicle_matrices(const Vehicle *v, float *body, float wheel[4][16]);

/* ---- AI (ai.c) ---- */
typedef struct {
    float lane;            /* preferred lateral offset */
    float skill;           /* 0.85 .. 1.0 of the grip limit */
    float lane_now;
} AiDriver;
void ai_drive(AiDriver *ai, Vehicle *v, int self, int n, const Track *t, const RoadGrid *g, float dt);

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
float audio_cpu_ms(void);   /* average main-CPU time of the mixer per 11.6 ms block */
float audio_streams(void);  /* average number of resampled sample streams per block */

/* ---- HUD (hud.c): GE commands added to the frame's main list ---- */
typedef struct {
    float speed_kmh, rpm01, redline_rpm, rpm;
    int gear, position, ncars, lap;
    float race_time;
} HudInfo;
void hud_draw(const HudInfo *h);

#endif
