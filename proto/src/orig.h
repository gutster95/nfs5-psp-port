/* The original NFS5 vehicle model and track collision (Porsche.exe), ported to C for the PSP.
 *
 * Source: the behaviour recovered from Porsche.exe by the prsche-disasm project (MIT,
 * https://github.com/xfynx/prsche-disasm, iteration 012 `original_vehicle`, `original_contact`,
 * `original_pair`, `original_support*`). Function names and field names keep the original addresses and
 * car-struct offsets so the port can be checked against that work. The original computes on the x87 stack;
 * this port computes in single precision (the PSP FPU has no double).
 *
 * Everything here runs in the original world: left-handed, y up, metres, unmirrored track coordinates
 * (tools/collision_data.py writes the collision data that way). physics.c converts to the renderer's
 * mirrored-x space.
 *
 * Scheduler (Sched_Step 0x414ff0): 64 steps per second. Even steps run the 32 Hz queue (track locate, inputs,
 * planar dynamics, ground contact, collisions); every step integrates position and orientation. */
#ifndef ORIG_H
#define ORIG_H
#include <stdint.h>

/* ---- carSpecs (car+0x760, 0x1c4 bytes): the .sim record after Sim_Load / Sim_DeriveFields ---- */
typedef union { float f; int32_t i; } OWord;
typedef struct { OWord w[0x1c4 / 4]; } OSpecs;
#define OS_F(s, off) ((s)->w[(off) >> 2].f)
#define OS_I(s, off) ((s)->w[(off) >> 2].i)
/* model: AICarData name (GT1/GT2/GT3/935 select tyre type 2, 959 sets the front weight); manual: 1 = manual box
   (drive factors x1.05). Tuning: the Quick Race defaults (fe.txt, tyre pressures 30). */
void ospecs_derive(OSpecs *s, const uint8_t sim[328], const char *model, int manual,
                   const uint8_t *const *parts, int nparts, const float *tune);   /* parts: installed nfs5.prt records or NULL */

/* ---- collision world (tracks/<name>.col) ---- */
typedef struct {
    float v[4][3];
    float center[3], normal[3], tangent[3];
    uint16_t flags;          /* material word: low nibble = surface (grip table row, bounce) */
    uint8_t nv, winding;
} OPoly;
typedef struct { float a[3], b[3]; uint16_t word; } OEdge;
/* track collision object (WTreeElem_CylinderObject / BoxObject, loader 0x4750b0) */
typedef struct OObj {
    uint8_t shape, flags;         /* 1 cylinder / 2 box; flags 1 drive-through, 2 smashes on contact, 0x80 smashed */
    uint16_t id;                  /* contact code low word (animdefs radius) */
    uint32_t tag;                 /* Base+0x44 FourCC */
    float bmin[3], bmax[3];
    float corner[4][2];           /* box footprint (x, z) */
    float radius;                 /* broad radius (cylinder 0.25) */
} OObj;
struct OSmack;
typedef struct {
    OPoly *poly; int npoly;
    OEdge *edge; int nedge;
    float x0, z0, cell; int nx, nz;
    uint32_t *pstart, *pidx;      /* per cell: polygon indices */
    uint32_t *estart, *eidx;      /* per cell: edge indices */
    uint32_t *estamp; uint32_t stamp;
    int autobahn;                 /* g_TrackIsAutobahn */
    struct OObj *obj; int nobj;   /* track objects (trees, pillars, boxes: .col v2) */
    struct OSmack *smk; int nsmk; /* smackables (signs, cones, posts, parked trucks: .col v3) */
    int bytes;
} OWorld;
void oworld_objects_reset(OWorld *w);
int oworld_add_box(OWorld *w, const float pos[3], const float ax[3][3], const float half[3], uint32_t tag);   /* smashed boxes back (race start) */
extern int g_oobj_hits, g_osmash, g_oobj_near;      /* object contacts / smashed boxes (log) */
int oworld_load(OWorld *w, const char *path);   /* 0 = ok */
void oworld_free(OWorld *w);

/* support owner (0x474060 / 0x474420 / 0x4745f0): the polygon under a point, cached */
typedef struct { int poly; uint8_t changed, missing; uint16_t flags; } OOwner;

/* ---- car ---- */
typedef struct {
    float query[3], point[3], normal[3], disp[3];
    float gap, compression, load, angle, noise[3];
    int airborne;
    float spin, cancel_normal;
    /* tyre record (V2) */
    int alt_grip, surface;
    float lat, f94, lng, cancel_lat, cancel_long, demand, grip, steer, skid;
    int locked, is_front;
} OWheel;

#define OCAR_MAX_POINTS 40
typedef struct OCar {
    const OSpecs *s;
    int res_14, res_20, res_24, res_518;      /* steering rate limit, traction control, ABS, light mode */
    int auto_box;                              /* [0x658098]: 1 = automatic */
    uint16_t body_surface_2c;
    uint8_t active_7f, frozen_7d, ground_on_7c, reortho_80;
    float field_84;
    int npoints;
    float body_points[OCAR_MAX_POINTS][3], world_points[OCAR_MAX_POINTS][3];
    float pos[3], vel[3], vel_dir[3], speed_35c;
    float ax[3][3];                            /* rows R (right), U (up), F (forward) */
    float ang[3];                              /* angular velocity, turns/s, world */
    float ground_right_39c, ground_up_3a0, ground_fwd_3a4;
    float half[3];                             /* collision box half extents +0x3a8 */
    float alt_normal[3], alt_base[3];          /* +0x3e8, +0x400 */
    float ground_ay_40c;
    uint16_t wheels_off_418;
    float ground_41c, ground_vy_420, height_424, height_428;
    int surface_464;
    float gnd[3][3];                           /* ground frame rows right / normal / forward +0x490 */
    float damage[10];                          /* zone damage +0x4e4 (0..100); [8] = +0x504, roof (set to 40 upside down) */
    const uint8_t *part[20];                   /* installed parts +0x768 (nfs5.prt records), NULL = empty slot */
    float part_dmg[20];                        /* their damage +0x164 during the race (see opart_damage_begin) */
    uint8_t flags_52c, flags_52d;
    int field_540, field_544, limiter_548;
    float boost_54c;
    OWheel w[4];
    float steer_smooth[2], landing_ad0;
    int field_b50, field_d2c;
    float ang_accel_d34[3], accel_d40[3], accel_d4c[3], vel_g[3], ang_g[3];
    /* controls / gearbox */
    uint8_t gas_d7c, brake_d7d; int8_t gear_req_d7e; uint8_t gas_eff_d7f, brake_eff_d80;
    int8_t prev_gear_d81, gear_d82; uint8_t downshift_d83; int8_t shift_timer_d84;
    uint8_t handbrake_d85;
    int steer_in_d90, steer_d94, reverse_d98;
    int ai_da8, start_db0;
    float rpm_db4;
    int spin_rear_db8, spin_front_dbc;
    float slip_ratio_dc0, pitch_filter_dc4, roll_filter_dc8, filter_e04, filter_e08;
    /* per-car copies of the step globals */
    float throttle, brake, steer_abs;          /* g_Throttle, g_Brake, g_SteerAbs */
    int front_contact, rear_contact;
    float gravity_local[3];
    OOwner owner[4];                           /* wheel support owners (w+4) */
    OOwner body;                               /* car+8 */
    /* inputs for the next 32 Hz step (Car_ReadInputs) */
    uint8_t in_gas, in_brake, in_handbrake; int in_steer; int in_event;   /* event 2 shift up, 3 shift down */
    /* outputs for the game */
    float impact_430;                          /* strength of the current impact (+0x430) */
    float impact_max;                          /* strongest impact since the game last read it */
    int edge_contacts;                         /* barrier contacts since the last read */
    float mass, inv_mass, inertia, inv_inertia, radius;   /* collision view (sim mass / 128, I = 6m) */
    int other_434;                             /* pair contact flag of the last impact */
    uint32_t code_438;                         /* contact code of the impact (class << 16 | sound code), 0x40f891 */
    uint32_t type_44c;                         /* object cars: contact sound code (Car_InitObjectShape 0x4a1280) */
    /* contact sound events of Car_ContactEffectsTick 0x40f891 (32 Hz), drained by the game: kind, patch, volume */
    uint8_t nsnd; uint8_t snd_kind[4], snd_patch[4]; float snd_vol[4];
} OCar;
/* smackable object (animdefs kSmackable): the original runs it as a flag-0x80 "object car" in the car list
   (prsche-disasm original_smackable.rs): asleep (+0x7d = frozen_7d) until a real car is within 10 m, part of the car
   pair collision while awake, woken for physics by its first hit (+0x7c = ground_on_7c), then Car_ObjectDynamicsTick
   0x4a1030 and the object branch of the ground tick. Body points = the 8 box corners (port). */
typedef struct OSmack {
    OCar car;
    float pos0[3], ax0[3][3], half0[3], mass0;   /* rest pose and shape (.col) */
    uint32_t tag;
    uint16_t type;                 /* contact code +0x44c */
    uint8_t have_plane, pad;
    float ground_prev, plane_n[3], plane_b[3];   /* last support plane (kept when the object leaves the support) */
    uint16_t plane_surface;
    OOwner own;
    uint32_t version;              /* bumped when the pose changes (the renderer rebuilds the object's groups) */
} OSmack;
extern int g_osmack_hits;
/* SND_coll.bnk slot of a contact sound (0x4a8e60: kind 0/3 by sound code, three variants without a direct repeat);
   -1 none. level = voice volume 0..127 (Sfx_PlayEvent 0x4a93c0) of an event volume */
int orig_contact_slot(int kind, int patch);
int orig_contact_level(int patch, float vol);          /* smackables hit since the race start (log) */
/* adds a smackable at rest (mission props: Factory Driver cones); returns its index or -1. The array may move. */
int oworld_add_smack(OWorld *w, const float pos[3], const float ax[3][3], const float half[3], float mass, uint32_t tag,
                     uint16_t type);

/* part damage across a race (0x493cf0): begin subtracts the share of the current zone damage from the stored part
   damage, end adds the share of the zone damage after the race back and returns the damage to store (0..100) */
void opart_damage_begin(OCar *c, const float stored[20]);
void opart_damage_end(const OCar *c, float out[20]);

/* a car at rest in neutral with the body points (car frame) and box half extents; flags_52c bit 0 = racer */
void ocar_init(OCar *c, const OSpecs *s, const float half[3], const float (*pts)[3], int npts, int racer);
/* pose: position (box centre) and body axes rows R, U, F; places the body on the ground (GroundAdapter.place) */
void ocar_place(OCar *c, const OWorld *w, const float pos[3], const float ax[3][3]);
/* Car_ResetDriveState 0x49e220 + 0x40f400: inputs, gear (1st with the automatic box), rpm, wheel records,
   angular velocity; start counter 0x3c (a short brake hold) */
void ocar_reset_drive(OCar *c);

/* global scheduler state */
extern int g_osched;          /* g_SchedStep [0x606ac4] */
extern int g_odamage;         /* DAMAGE option [0x657a2c]: zone damage and the flip event */
void orig_seed(uint32_t seed);
uint32_t orig_rand(void);     /* one draw of the original LCG */
extern void (*g_oinput_hook)(OCar **cars, int n);   /* called after the track locate of an input step */
/* race start: the scheduler at the green light (0x1c0), every car's start counter running */
void orig_race_start(OCar **cars, int n);
void ocar_countdown_rev(OCar *c, float throttle);   /* engine in neutral while the grid is held */
/* one 64 Hz scheduler step for all cars (cars[0..n)) */
void orig_step(OCar **cars, int n, const OWorld *w);

/* engine/tyre helpers for the game layer */
static inline int ocar_gear(const OCar *c) { return c->gear_d82; }   /* 0 R, 1 N, 2.. 1st.. */
#endif
