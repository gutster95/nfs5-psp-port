/* Game layer: road collision, vehicle physics, AI drivers, engine audio, HUD. Runs on the main CPU. */
#ifndef GAME_H
#define GAME_H
#include "engine.h"
#include "orig.h"
#include "oai.h"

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
extern int g_ground_top;   /* 1: road_ground returns the highest surface (terrain overlapping the road a few cm above it) */
/* deepest wall segment overlapping the circle (x, z, r) within the height range ylo..yhi:
   returns 1 with the push-out direction (from the wall to the circle centre) and the penetration */
int road_wall(const RoadGrid *g, float x, float z, float r, float ylo, float yhi, float *nx, float *nz, float *pen);
/* first wall crossed by the line a -> b (xyz; walls whose height range overlaps the line's): 0..1, 1 = free */
float road_ray(const RoadGrid *g, const float *a, const float *b);
/* advance/retreat a path index so that it is the slice nearest to (x, z); returns lateral offset (left +) */
float path_track(const Track *t, int *idx, float x, float z, float *frac);

/* ---- vehicle physics (physics.c) ---- */
typedef struct {
    char name[40], model[12];            /* .sim variant name, AICarData model (tyre type, 959 weight) */
    float mass, wheelbase, redline;      /* kg, m, rpm (HUD, audio, AI) */
    float grip;                          /* AI: tyre grip relative to a 993 */
    OSpecs os;                           /* original carSpecs after Sim_Load / Sim_DeriveFields */
    float half[3];                       /* collision box half extents (original body frame) */
    float pts[OCAR_MAX_POINTS][3];       /* body points (BndP), the first four are the wheel contacts */
    int npts;
    const uint8_t *part[20];             /* installed parts (nfs5.prt records), NULL = empty */
    float part_stored[20];               /* their damage before the race (0..100) */
} CarParams;

typedef struct {
    float x, z;            /* body frame: x left, z forward (model space) */
    float hub_y, radius;   /* hub height above the model's ground plane, visual tyre radius */
} WheelGeo;

typedef struct {
    /* inputs */
    float steer_in, throttle, brake;     /* steer -1..1 (+ = left) */
    float handbrake;                     /* 0..1, locks the rear wheels */
    int abs, tcs;                        /* driver aids: OCar res+0x24 (ABS), res+0x20 (rear traction) */
    int manual, shift_req;               /* manual gearbox: shift request +1 up, -1 down */
    float dmg[4];                        /* damage zones 0..1 (front, rear, left, right): handling effects */
    float air_time;                      /* seconds without ground contact */
    /* state */
    float px, py, pz, vx, vy, vz;        /* world */
    float yaw, yaw_rate, pitch, pitch_rate, roll, roll_rate;
    float steer;                         /* front wheel angle, rad */
    float w[4], spin[4], comp[4], ground_h[4];   /* wheel angular velocity, roll angle, spring travel, last ground */
    float rcomp[4];                      /* spring travel as drawn: smoothed (the physics updates it at 32 Hz) */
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
    float stuck_time, wall_time, wall_gap;
    int watch_timer, watch_phase;        /* Car_ResetWatch 0x40f740: +0x1100 timer (32 Hz ticks), step parity */
    int dir;                             /* traffic: -1 drives against the centre-line direction */
    float hit[4];                        /* impacts since the last read: velocity change (m/s) at the front, rear,
                                            left, right (collected by the physics, consumed by the damage model) */
    float impact;                        /* strongest collision since the last read (crash sound, m/s) */
    int ai;                              /* driven by the AI (original: steering smoothing, automatic box) */
    float cpos[3], cax[3][3], ppos[3], pax[3][3];   /* render pose after the last / previous 64 Hz step */
    float rpos[3], rax[3][3];            /* interpolated render pose of this frame */
    float sup[3], sfwd[3];               /* render attitude low-passed (vehicles_interp): up, forward */
    int s_ok;                            /* sup/sfwd valid (0 after a reset: snap)                    */
    const CarParams *p;
    WheelGeo wg[4];
    OCar oc;                             /* the original vehicle state */
    OaCar oa;                            /* the original AI fields (node locator, planner state) */
    int placed;
    int finished;                        /* crossed the finish line (no restart at the end of a point-to-point) */
    int name_sid;                        /* AI racer: driver name (festrings id from nfs5.per), 0 = none */
    int driver;                          /* AI racer: nfs5.per record, -1 = none */
    int out;                             /* knocked out: no longer simulated or drawn */
} Vehicle;

void car_params_load(CarParams *p, const char *sim_path, const char *phy_path, int manual, const float *tune);
void car_params_parts(const uint8_t *const *parts, int n, const float *dmg);   /* installed parts for the next load */   /* .sim + .phy (NULL: next to the .sim) */
extern OWorld g_oworld;                                     /* original support polygons and barrier edges */
void physics_unload(void);   /* frees the collision world and the AI graph */
int physics_load_track(const char *col_path, int autobahn); /* tracks/<name>.col; 0 = ok */
/* objects.c: track groups of smackables / smashing boxes (group flag 0x40) follow their objects */
int objects_setup(Track *t, const OWorld *w, const char *smp);   /* after mission props; returns the matched groups;
                                                                    smp = tracks/<t>.smp (crate pieces) */
extern int g_anims, g_anim_verts;                               /* ambient animations (.anm), their vertices */
extern int g_debris_sets;                                       /* smashing boxes with a piece set */
extern int g_objects_flagged, g_objects_bytes;
int objects_update(Track *t, const OWorld *w, float dt);    /* after the physics steps (dt = their time); groups rebuilt */
void objects_free(void);
void objects_animate(Track *t, float dt, const float *eye, const float *back, float far);   /* ambient article animations (.anm) by dt seconds, every frame; eye NULL = all */
void vehicles_race_start(Vehicle *v, int n);                /* green light for all cars */
extern OaTrack g_oai;                                       /* the original AI's node graph and tables */
int physics_load_ai(const char *ai_path, const char *per_path);   /* tracks/<name>.ai, ai/drivers.per */
void vehicles_ai_setup(Vehicle *v, int nracers, int difficulty, const int *force);   /* opponents' drivers (force[i] >= 0: that nfs5.per record) */
void vehicle_place_grid(Vehicle *v, const Track *t, int start, int racers, int g);   /* original start grid */
int vehicles_node_at_slice(const Track *t, int slice);
void vehicles_interp(Vehicle *v, int n, float alpha, float dt);       /* render pose between the last two steps */
void car_wheels_from_model(const CarModel *m, WheelGeo *wg);
void vehicle_place(Vehicle *v, const Track *t, const RoadGrid *g, int slice, float lat);
extern int g_free_roam;
extern int g_resets;   /* Car_ResetWatch resets (log) */
extern int g_hud_mirror;   /* hud.c: mirrored map (MIRROR races) */
void vehicle_place_at(Vehicle *v, const Track *t, const float pos[3], const float fwd[3]);   /* original world pose */
/* one 64 Hz scheduler step of the original model for all cars, then laps and resets */
extern int g_upshifts, g_downshifts, g_hunts;   /* gearbox statistics (bench) */
extern const Vehicle *g_air_car;
extern float g_air_max;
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
    EnvVert *env;          /* the reflection stream with the deformed positions (CarModel.env order) */
} CarDamage;
void damage_hit(CarDamage *d, float hit[4]);                 /* consumes Vehicle.hit */
/* rebuilds up to `budget` vertices; returns vertices done, *done = 1 when a pass completed */
int damage_update(CarDamage *d, const CarModel *m, int budget, int *done);
#define damage_verts(d) ((d)->ready ? (const Vert *)(d)->buf : (const Vert *)0)
#define damage_env(d) ((d)->ready ? (const EnvVert *)(d)->env : (const EnvVert *)0)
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
/* engine sound bank (data/sound/<bank>.snd); returns a bank handle (same name -> same handle) or < 0;
   lite: exterior voices and gear shift only (other cars than the player) */
int audio_bank_load(const char *path, const char *name, int lite);
const char *audio_bank_name(int bank);
void audio_mix_stats(float *o, int reset);   /* RMS dBFS: player engine, cars, music, output; [4] min limiter dB */
int audio_engine_peak(int i, int reset);   /* largest engine sample of car i before its volume (log) */
int audio_engine_spl(int i, int k);   /* field k of car i's engine mix parameters */
void audio_banks_free(void);
int audio_banks_bytes(void);
/* per car: bank handle, original view mode (0 cockpit, 1 bumper, 2 tail cameras, 3 other / opponents), engine
   rpm, redline rpm, throttle 0..1, volume 0..1 (distance), pan -1..1, tyre squeal 0..1 */
void audio_set_voice(int i, int bank, int mode, float rpm, float redline, float load, float vol, float pan,
                     float squeal);
void audio_set_engine_level(int i, const float *g);   /* loudness match per view mode 0..3; NULL = 1 */
void audio_set_engine_spl(int i, const int32_t *spl);   /* the car variant's .spl (13 ints); NULL = defaults */
void audio_set_front_back(int i, float fb);   /* listener behind (+1) .. in front of (-1) the car (modes 2, 3) */
void audio_engine_upshift(int i);             /* throttle cut of an upshift (5 mixer updates) */
void audio_engine_start(int i);               /* start sample, the loops fade in over its end */
void audio_set_voices(int n);
/* playback rate factor of the tyre squeal loop (1 = recorded pitch) */
void audio_set_squeal_pitch(int i, float pitch);
void audio_speech_play(const int16_t *pcm, uint32_t n, uint32_t rate);   /* NULL: stop */
extern volatile float g_audio_speech;
/* speech.c: race announcer (data/sound/speech.snd + speech.txt) */
int speech_load(const char *snd_path, const char *txt_path);
int speech_phrase_count(const char *phrase);
void speech_say(const char *phrase, int idx);   /* phrase class without "phrase_k", lower case */
void speech_stop(void);
extern volatile float g_audio_engine, g_audio_sfx;   /* option levels 0..1 */
void audio_set_horn(int i, int on);              /* horn loop of the car's engine bank while on */
void audio_shift(int bank, float vol, float pan); /* gear shift one-shot of an engine bank */
void audio_set_squeal_sample(int i, int idx);   /* squeal slot 0x28 + idx (by surface and tyres), -1: plain skid loop */
void audio_set_rumble(int i, int idx, float amount, float pitch);   /* surface rumble 0x11 + idx, amount 0..1 */
int audio_fx_range(int rumble, int idx);         /* pitch range of a squeal/rumble sample (semitones, PT tag 0x0a) */
void audio_set_scrape(int i, float scrape);                  /* wall scrape loop 0..1 */
int audio_sfx_load(const char *path);                        /* data/sound/sfx.snd; returns samples or < 0 */
void audio_sfx_thunder(int k, float pan);                    /* thunder sample 0..8 */
void audio_sfx_contact(int slot, float vol, float pan);      /* original contact sound, SND_coll slot 0x30..0x7f */
float audio_cpu_ms(void);   /* average main-CPU time of the mixer per 11.6 ms block */
float audio_streams(void);  /* average number of resampled sample streams per block */

/* ---- music (music.c): the game's music streams, decoded by a streaming thread ---- */
typedef struct {
    float dec_ms, io_ms;   /* main-CPU time per 11.6 ms of output: EA-XA decoding, memory stick reads */
    int underruns, reads;
} MusicStats;
int music_init(const char *base);              /* reads data/music/list.txt, starts the thread; returns tracks */
void music_play(const char *kind);             /* next track whose id starts with kind ("game", "menu"), "list" = the
                                                  playlist; "" = stop */
void music_set_volume(float v);
const char *music_track(void);
int music_current(void);                       /* index of the playing track, -1 = none */
int music_count(void);
const char *music_id(int i);                   /* "game01" */
const char *music_title(int i);                /* "Rezidue / Morphadron" */
int music_seconds(int i);                      /* length (reads the stream header once) */
int music_elapsed(void);                       /* seconds of the current track played */
void music_set_playlist(const int *ids, int n, int random);   /* kind "list" (race music) */
void music_skip(int d);                        /* next / previous track of the current kind */
void music_mix(int32_t *acc, int n, int out_rate);   /* audio thread */
void music_stats(MusicStats *st, int reset);

/* ---- HUD (hud.c): GE commands added to the frame's main list ---- */
/* in-race display options (the original's Display.* accessors, config keys 0x5b..0x69; defaults from
   savedata/XXhud2XX.hud): values index the option's string list (fe_game.c) */
enum { DISP_SPEEDO, DISP_UNITS, DISP_TACH, DISP_DAMAGE, DISP_MAP, DISP_MAPSCALE, DISP_OPPLIST, DISP_SPLITS,
       DISP_COLS, DISP_TRANSLUCENT, DISP_REARVIEW, DISP_RECORD, DISP_GEAR, DISP_LAYOUT, DISP_N };
extern int g_disp[DISP_N];
typedef struct {
    float speed_kmh, rpm01, redline_rpm, rpm;
    int gear, position, ncars, lap;
    int nlaps;             /* laps of a circuit race, 0 = no lap rows */
    float race_time;
    /* map: track centre line and cars (world x, z; car 0 = player), player heading */
    const float *path_xyz;               /* npath points, stride path_stride floats */
    int npath, path_stride, nmap;
    float map_x[MAX_CARS], map_z[MAX_CARS], yaw;
    /* opponent list: racers by position, their names; record lap, player's damage zones (front, rear, left,
       right 0..1), the player's finishing place (0 = racing) */
    int nrace, order[MAX_CARS];
    const char *const *names;
    uint32_t col[MAX_CARS];              /* racer's paint (ABGR) for the list's colour squares */
    float gap[MAX_CARS];                 /* seconds ahead (+) / behind (-) of the player (list column) */
    float record, best, last, dmg[4];
    float zdmg[9];                       /* the player's original damage zones 0..8 (0..100), car +0x4e4.. */
    int place_done;
    /* Factory Driver: time limit left (s, shown when limit > 0), cones knocked and the cone limit (-1 none) */
    float limit, limit_left;
    int cones, cone_limit, mission;
} HudInfo;
void hud_setup(const uint8_t *car_record, int mph, int night);   /* nfs5.car record (NULL: default gauges) */
void hud_gauge_angles(float kmh, float rpm, float out[2]);       /* cockpit needles: dial angles in degrees */
void hud_draw(const HudInfo *h);
void hud_countdown(float t);   /* 3..0 s left: the original 3-2-1 digits (inside fe_begin2d/fe_end2d) */

#endif
