/* Vehicle layer: the game's Vehicle (inputs, camera, HUD, AI, audio, damage) on top of the original NFS5
 * vehicle model and track collision (orig.c).
 *
 * The original runs in its own world: unmirrored track coordinates (left-handed), body axes rows R (right),
 * U (up), F (forward). The renderer mirrors x (M = diag(-1, 1, 1)). Car models are stored with front = +z and
 * their right side at -x; the original body frame is the model with x negated and y relative to the box centre:
 * body = (-mx, my - hy, mz). Hence the model matrix has the columns -M R, M U, M F and the origin M pos - hy M U.
 *
 * Clock: 64 fixed steps per second (Sched_Step); the render pose is interpolated between the last two steps.
 */
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "game.h"

#define TWO_PI 6.2831853f

OWorld g_oworld;
OaTrack g_oai;
static float g_drivers[64][9];   /* nfs5.per: level, skill values and ranges */
static uint16_t g_driver_sid[64];  /* nfs5.per +4: driver name (festrings id) */
static int g_ndrivers;
float g_phys_alpha = 1.0f;
int g_upshifts, g_downshifts, g_hunts;
const Vehicle *g_air_car;
float g_air_max;

static float rd_f(const uint8_t *d, int o) { float f; memcpy(&f, d + o, 4); return f; }

void physics_unload(void) {
    oworld_free(&g_oworld);
    oai_free(&g_oai);
}

int physics_load_track(const char *col_path, int autobahn) {
    oworld_free(&g_oworld);
    int e = oworld_load(&g_oworld, col_path);
    g_oworld.autobahn = autobahn;
    return e;
}

int physics_load_ai(const char *ai_path, const char *per_path) {
    oai_free(&g_oai);
    int e = oai_load(&g_oai, ai_path);
    FILE *f = fopen(per_path, "rb");
    g_ndrivers = 0;
    if (f) {
        uint8_t r[0x2c];
        while (g_ndrivers < 64 && fread(r, 1, sizeof(r), f) == sizeof(r)) {
            int16_t level;
            memcpy(&level, r + 8, 2);
            uint16_t sid;
            memcpy(&sid, r + 4, 2);
            g_driver_sid[g_ndrivers] = sid;
            float *d = g_drivers[g_ndrivers++];
            d[0] = level;
            static const int off[8] = {0x0c, 0x14, 0x1c, 0x24, 0x10, 0x18, 0x20, 0x28};
            for (int k = 0; k < 8; k++) memcpy(&d[1 + k], r + off[k], 4);
        }
        fclose(f);
    }
    return e;
}

/* Quick Race opponents (FUN_004e3160): distinct drivers of the difficulty level, their skill values to each AI
   car (res+0x154); the player's autopilot uses the fe.txt defaults (1.0, ranges 0) */
void vehicles_ai_setup(Vehicle *v, int nracers, int difficulty, const int *force) {
    g_oai_skill = difficulty;
    int pool[64], np = 0;
    for (int i = 0; i < g_ndrivers; i++) {
        if ((int)g_drivers[i][0] != difficulty) continue;
        int taken = 0;
        for (int k = 1; force && k < nracers; k++) if (force[k] == i) taken = 1;
        if (!taken) pool[np++] = i;
    }
    for (int i = 0; i < nracers; i++) {
        float *sk = v[i].oa.skill154;
        v[i].driver = -1;
        v[i].name_sid = 0;
        int pick = -1;
        if (i > 0 && force && force[i] >= 0 && force[i] < g_ndrivers) pick = force[i];
        else if (i > 0 && np > 0) {
            int k = (int)(orig_rand() % (uint32_t)np);
            pick = pool[k];
            pool[k] = pool[--np];
        }
        if (pick < 0) {
            for (int k = 0; k < 8; k++) sk[k] = k < 4 ? 1.0f : 0.0f;
            continue;
        }
        memcpy(sk, &g_drivers[pick][1], 8 * sizeof(float));
        v[i].driver = pick;
        v[i].name_sid = g_driver_sid[pick];
    }
}

/* .sim (the game's record) + .phy (converter: box, body points, model name) */
static const uint8_t *const *s_parts;
static const float *s_pdmg;
static int s_nparts;
void car_params_parts(const uint8_t *const *parts, int n, const float *dmg) { s_parts = parts; s_nparts = n; s_pdmg = dmg; }

void car_params_load(CarParams *p, const char *sim_path, const char *phy_path, int manual, const float *tune) {
    uint8_t d[328];
    memset(p, 0, sizeof(*p));
    FILE *f = fopen(sim_path, "rb");
    int ok = f && fread(d, 1, 328, f) == 328;
    if (f) fclose(f);
    if (!ok && phy_path) {   /* the variant's .sim is missing: the model's own next to its .phy */
        char alt[320];
        snprintf(alt, sizeof(alt), "%s", phy_path);
        char *dot = strrchr(alt, '.');
        if (dot) strcpy(dot, ".sim");
        f = fopen(alt, "rb");
        ok = f && fread(d, 1, 328, f) == 328;
        if (f) fclose(f);
    }
    if (!ok) memset(d, 0, sizeof(d));
    memcpy(p->name, d, 39);
    p->mass = rd_f(d, 64);
    p->wheelbase = rd_f(d, 68) * 0.001f;
    p->redline = rd_f(d, 148);
    if (!(p->redline > 3000)) p->redline = 6000;
    /* .phy next to the .sim */
    char phy[320];
    snprintf(phy, sizeof(phy), "%s", phy_path ? phy_path : sim_path);
    char *dot = strrchr(phy, '.');
    if (dot && !phy_path) strcpy(dot, ".phy");
    f = fopen(phy, "rb");
    uint8_t h[40];
    int np = 0;
    if (f && fread(h, 1, 40, f) == 40 && !memcmp(h, "NF5P", 4)) {
        uint32_t n;
        memcpy(&n, h + 8, 4);
        memcpy(p->model, h + 12, 11);
        float box[6];
        if (fread(box, 4, 6, f) == 6) {
            memcpy(p->half, box, 12);
            np = n > OCAR_MAX_POINTS ? OCAR_MAX_POINTS : (int)n;
            if ((int)fread(p->pts, 12, np, f) != np) np = 0;
        }
    }
    if (f) fclose(f);
    if (np < 4 || !(p->half[0] > 0.3f)) {
        p->half[0] = 0.85f; p->half[1] = 0.62f; p->half[2] = 2.1f;
        np = 4;
        for (int i = 0; i < 4; i++) {
            p->pts[i][0] = (i & 1) ? 0.72f : -0.72f;
            p->pts[i][1] = -0.62f;
            p->pts[i][2] = i < 2 ? 1.2f : -1.1f;
        }
    }
    p->npts = np;
    ospecs_derive(&p->os, d, p->model, manual, s_parts, s_nparts, tune);
    memset(p->part, 0, sizeof(p->part));
    memset(p->part_stored, 0, sizeof(p->part_stored));
    for (int k = 0; k < s_nparts && k < 20; k++) { p->part[k] = s_parts[k]; p->part_stored[k] = s_pdmg ? s_pdmg[k] : 0; }
    s_nparts = 0;
    s_parts = NULL;
    s_pdmg = NULL;
    /* AI corner speeds: tyre grip relative to a 993 (derived mu ~ 1.2) */
    p->grip = OS_F(&p->os, 0xf4) / 1.2f;
    if (!(p->grip > 0.6f && p->grip < 1.8f)) p->grip = 1.0f;
    if (!(p->wheelbase > 1.5f && p->wheelbase < 4.0f)) p->wheelbase = 2.3f;
}

void car_wheels_from_model(const CarModel *m, WheelGeo *wg) {
    float lo[4][3], hi[4][3];
    int seen[4] = {0};
    for (int k = 0; k < 4; k++)
        for (int a = 0; a < 3; a++) { lo[k][a] = 1e9f; hi[k][a] = -1e9f; }
    for (uint32_t i = 0; i < m->lod_count[0]; i++) {
        const Batch *b = &m->batches[m->lod_first[0] + i];
        if (b->part < 1 || b->part > 4) continue;
        int k = b->part - 1;
        seen[k] = 1;
        for (uint32_t j = 0; j < b->count; j++) {
            const Vert *v = &m->verts[b->first + j];
            float p[3] = {v->x, v->y, v->z};
            for (int a = 0; a < 3; a++) {
                if (p[a] < lo[k][a]) lo[k][a] = p[a];
                if (p[a] > hi[k][a]) hi[k][a] = p[a];
            }
        }
    }
    for (int k = 0; k < 4; k++) {
        if (seen[k]) {
            wg[k].x = (lo[k][0] + hi[k][0]) * 0.5f;
            wg[k].z = (lo[k][2] + hi[k][2]) * 0.5f;
            wg[k].radius = (hi[k][1] - lo[k][1]) * 0.5f;
            wg[k].hub_y = (lo[k][1] + hi[k][1]) * 0.5f;
        } else {
            wg[k].x = (k & 1) ? -0.75f : 0.75f;
            wg[k].z = k < 2 ? 1.2f : -1.1f;
            wg[k].radius = 0.31f;
            wg[k].hub_y = 0.31f;
        }
        if (wg[k].radius < 0.2f) wg[k].radius = 0.2f;
    }
}

/* render pose from the original state: model origin (render space) and model axes */
static void render_pose(const OCar *c, float hy, float *pos, float ax[3][3]) {
    /* columns: model x = -M R, model y = M U, model z = M F */
    ax[0][0] = c->ax[0][0]; ax[0][1] = -c->ax[0][1]; ax[0][2] = -c->ax[0][2];
    ax[1][0] = -c->ax[1][0]; ax[1][1] = c->ax[1][1]; ax[1][2] = c->ax[1][2];
    ax[2][0] = -c->ax[2][0]; ax[2][1] = c->ax[2][1]; ax[2][2] = c->ax[2][2];
    pos[0] = -c->pos[0] - hy * ax[1][0];
    pos[1] = c->pos[1] - hy * ax[1][1];
    pos[2] = c->pos[2] - hy * ax[1][2];
}

/* game view of the original state after a step */
static void sync(Vehicle *v) {
    OCar *c = &v->oc;
    memcpy(v->ppos, v->cpos, sizeof(v->ppos));
    memcpy(v->pax, v->cax, sizeof(v->pax));
    render_pose(c, c->half[1], v->cpos, v->cax);
    float yaw = atan2f(v->cax[2][0], v->cax[2][2]);
    float d = yaw - v->yaw;
    if (d > 3.14159265f) d -= TWO_PI;
    if (d < -3.14159265f) d += TWO_PI;
    v->yaw_rate = v->yaw_rate * 0.5f + d * 64.0f * 0.5f;
    v->yaw = yaw;
    v->px = v->cpos[0]; v->py = v->cpos[1]; v->pz = v->cpos[2];
    v->speed = c->vel[0] * c->ax[2][0] + c->vel[1] * c->ax[2][1] + c->vel[2] * c->ax[2][2];
    v->rpm = c->rpm_db4;
    int g = c->gear_d82;
    int old = v->gear;
    v->gear = g == 0 ? -1 : g - 1;
    if (v->gear > old && old >= 1) g_upshifts++;
    if (v->gear < old && v->gear >= 1) g_downshifts++;
    float sk = 0;
    for (int i = 0; i < 4; i++) {
        if (c->w[i].skid > sk) sk = c->w[i].skid;
        /* wheel visuals: spin in turns, steer in 1/256 turn per unit (Wheel_TyreForce) */
        v->spin[i] = c->w[i].spin * TWO_PI;
        v->comp[i] = c->w[i].compression;
    }
    v->slip = sk;
    float lock = OS_F(c->s, 0xfc) * 0.05882353f * (1.0f / 256.0f) * TWO_PI;
    v->steer = -(c->w[0].steer + c->w[1].steer) * 0.5f * lock;
    int air = c->w[0].airborne && c->w[1].airborne && c->w[2].airborne && c->w[3].airborne;
    v->air_time = air ? v->air_time + 1.0f / 64 : 0;
    if (v == g_air_car && v->air_time > g_air_max) g_air_max = v->air_time;
}

/* nearest centre-line slice to a render-space point (placement only) */
static int nearest_slice(const Track *t, float x, float z) {
    int best = 0;
    float bd = 1e30f;
    for (int i = 0; i < t->npath - 1; i++) {
        float dx = t->path[i].x - x, dz = t->path[i].z - z, d = dx * dx + dz * dz;
        if (d < bd) { bd = d; best = i; }
    }
    return best;
}

/* puts the car at pos (original world, box centre or above) with axes R, U, F onto the ground and resets its
   drive state, AI fields and path tracking */
static void place_orig(Vehicle *v, const Track *t, const float pos[3], const float ax[3][3], int slice) {
    const CarParams *p = v->p;
    OCar *c = &v->oc;
    v->s_ok = 0;   /* drawn attitude: snap to the new pose */
    if (c->s != &p->os) {
        ocar_init(c, &p->os, p->half, (const float (*)[3])p->pts, p->npts, v->dir == 0);
        memcpy(c->part, p->part, sizeof(c->part));
    }
    ocar_reset_drive(c);
    ocar_place(c, &g_oworld, pos, ax);
    c->start_db0 = 0x40;
    v->yaw_rate = 0;
    v->speed = 0;
    v->air_time = 0;
    v->stuck_time = v->wall_time = 0;
    v->gear = 1;
    v->rpm = 0;
    v->shift_req = 0;
    sync(v);
    memcpy(v->ppos, v->cpos, sizeof(v->ppos));
    memcpy(v->pax, v->cax, sizeof(v->pax));
    /* render pose = the placed pose (cars held on the grid are drawn before the first physics step) */
    memcpy(v->rpos, v->cpos, sizeof(v->rpos));
    memcpy(v->rax, v->cax, sizeof(v->rax));
    v->yaw = atan2f(v->cax[2][0], v->cax[2][2]);
    if (slice < 0) slice = nearest_slice(t, v->px, v->pz);
    v->path_idx = slice;
    v->path_frac = 0;
    v->lat = path_track(t, &v->path_idx, v->px, v->pz, &v->path_frac);
    v->progress = (float)v->laps * t->npath + v->path_idx + v->path_frac;
    if (g_oai.nnodes) {
        int laps = v->oa.laps;
        float lf = v->oa.last_fraction;
        oai_car_init(&v->oa, &g_oai, &p->os, oai_model(&g_oai, p->model), c->pos, v->dir == 0);
        if (v->placed) { v->oa.laps = laps; v->oa.last_fraction = lf; }
        v->oa.progress = (float)v->oa.laps + v->oa.last_fraction;
    }
    v->placed = 1;
}

void vehicle_place(Vehicle *v, const Track *t, const RoadGrid *g, int slice, float lat) {
    (void)g;
    if (slice < 0) slice = 0;
    if (slice > t->npath - 2) slice = t->npath - 2;
    const PathPt *a = &t->path[slice], *b = &t->path[slice + 1];
    float fx = b->x - a->x, fz = b->z - a->z, l = sqrtf(fx * fx + fz * fz);
    if (l < 1e-3f) { fx = 0; fz = 1; l = 1; }
    fx /= l; fz /= l;
    float rx = a->x + fz * lat, rz = a->z - fx * lat;   /* render space */
    if (v->dir < 0 || (v->dir == 0 && g_oai_reverse)) { fx = -fx; fz = -fz; }   /* oncoming traffic, backward races */
    /* original world: x negated; axes R, U, F (left-handed: R = U x F) */
    float F[3] = {-fx, 0, fz};
    float ax[3][3] = {{F[2], 0, -F[0]}, {0, 1, 0}, {F[0], F[1], F[2]}};
    float pos[3] = {-rx, a->y + v->p->half[1] + 0.3f, rz};
    place_orig(v, t, pos, ax, slice);
    v->lat = lat;
}

int g_resets;      /* Car_ResetWatch resets since the race start (log) */
int g_free_roam;   /* Factory Driver courses: no reset when far from the centre line or at its end */

/* a pose in the original world (Factory Driver start trigger, 0x410430): position and forward direction,
   up = world up; the body is put onto the ground by ocar_place */
void vehicle_place_at(Vehicle *v, const Track *t, const float pos[3], const float fwd[3]) {
    float fx = fwd[0], fz = fwd[2], l = sqrtf(fx * fx + fz * fz);
    if (l < 1e-4f) { fx = 0; fz = 1; l = 1; }
    fx /= l; fz /= l;
    float ax[3][3] = {{fz, 0, -fx}, {0, 1, 0}, {fx, 0, fz}};
    float p[3] = {pos[0], pos[1] + v->p->half[1] + 0.3f, pos[2]};
    place_orig(v, t, p, ax, -1);
}

/* the original start grid (oai_grid_slot) ahead of graph node `start`; falls back to the centre line */
void vehicle_place_grid(Vehicle *v, const Track *t, int start, int racers, int g) {
    if (!g_oai.nnodes) {
        int row = (racers - g) / 2;
        vehicle_place(v, t, NULL, 24 + (row * 8) / 6, (g & 1) ? -2.2f : 2.2f);
        return;
    }
    float pos[3], ax[3][3];
    oai_grid_slot(&g_oai, start, racers, g, pos, ax, NULL);
    for (int k = 0; k < 3; k++) pos[k] += ax[1][k] * v->p->half[1];
    place_orig(v, t, pos, ax, -1);
}

/* graph node nearest to a centre-line slice (bench spots) */
int vehicles_node_at_slice(const Track *t, int slice) {
    if (!g_oai.nnodes) return 0;
    if (slice < 0) slice = 0;
    if (slice >= t->npath) slice = t->npath - 1;
    float p[3] = {-t->path[slice].x, t->path[slice].y, t->path[slice].z};
    return oai_locate(&g_oai, p, 0);
}

void vehicles_race_start(Vehicle *v, int n) {
    static OCar *cars[MAX_CARS];
    for (int i = 0; i < n && i < MAX_CARS; i++) cars[i] = &v[i].oc;
    orig_seed(8165);
    oworld_objects_reset(&g_oworld);
    orig_race_start(cars, n);
}

static uint8_t pedal(float x) {
    if (!(x > 0)) return 0;
    if (x >= 1) return 254;
    return (uint8_t)(x * 254.0f);
}

static Vehicle **s_vp;   /* the vehicles in the step (eliminated ones left out), in OCar order */
static int s_nveh;
/* prio 6 locate of every car on the node graph, race order, then the AI planners of the AI racers */
static void ai_hook(OCar **cars, int n) {
    static OaCar *ai[MAX_CARS];
    if (!g_oai.nnodes) return;
    for (int i = 0; i < n; i++) {
        ai[i] = &s_vp[i]->oa;
        oai_track_locate(ai[i], &g_oai, cars[i]);
    }
    for (int i = 0; i < n; i++) {   /* order 0x417710: by progress, ascending (index 0 = last) */
        int k = 0;
        for (int j = 0; j < n; j++)
            if (ai[j]->progress < ai[i]->progress || (ai[j]->progress == ai[i]->progress && j < i)) k++;
        ai[i]->order = k;
    }
    for (int i = 0; i < n; i++)
        if (s_vp[i]->ai && s_vp[i]->dir == 0) oai_plan(ai, cars, n, i, 0, &g_oai);
}

void vehicles_step(Vehicle *v, int n, const Track *t, const RoadGrid *g, float h) {
    (void)h;
    static OCar *cars[MAX_CARS];
    static Vehicle *vp[MAX_CARS];
    int all = n;
    n = 0;
    for (int i = 0; i < all; i++) if (!v[i].out) vp[n++] = &v[i];   /* knocked-out cars leave the race */
    s_vp = vp;
    s_nveh = n;
    g_oinput_hook = ai_hook;
    for (int i = 0; i < n; i++) {
        Vehicle *e = vp[i];
        OCar *c = &e->oc;
        cars[i] = c;
        /* Car_ReadInputs: the 32 Hz queue reads the latest input word */
        c->ai_da8 = e->ai;
        c->auto_box = e->manual ? 0 : 1;
        c->res_24 = e->abs;
        c->res_20 = e->tcs;
        c->in_gas = pedal(e->throttle);
        c->in_brake = pedal(e->brake);
        c->in_handbrake = e->handbrake > 0.5f;
        int st = (int)(-e->steer_in * 126.0f);
        c->in_steer = st > 126 ? 126 : st < -126 ? -126 : st;
        if (e->shift_req) { c->in_event = e->shift_req > 0 ? 2 : 3; e->shift_req = 0; }
        c->impact_max = 0;
        c->edge_contacts = 0;
    }
    float dmg_before[MAX_CARS][10];
    for (int i = 0; i < n; i++) memcpy(dmg_before[i], vp[i]->oc.damage, sizeof(dmg_before[i]));
    orig_step(cars, n, &g_oworld);
    for (int i = 0; i < n; i++) {
        Vehicle *c = vp[i];
        OCar *o = &c->oc;
        sync(c);
        /* port safety net, see below: racers far off their locator node on the AI graph (which holds the alternative
           routes) go back onto that node through the AI reset */
        if (!g_free_roam && g_oai.nnodes && c->dir == 0 && c->oa.node >= 0 && c->oa.node < g_oai.nnodes &&
            isfinite(o->pos[0]) && isfinite(o->pos[1]) && isfinite(o->pos[2])) {
            const OaNode *nd = &g_oai.node[c->oa.node];
            float d[3] = {o->pos[0] - nd->pos[0], o->pos[1] - nd->pos[1], o->pos[2] - nd->pos[2]};
            float lg = d[0] * nd->lat[0] + d[1] * nd->lat[1] + d[2] * nd->lat[2];
            float hg = d[0] * nd->up[0] + d[1] * nd->up[1] + d[2] * nd->up[2];
            if (fabsf(lg) > 60.0f || hg < -15.0f) { c->oa.event = 5; g_resets++; }
        }
        if (c->oa.event == 5 && g_oai.nnodes) {   /* AI reset request: back onto its node, facing along it */
            c->oa.event = 0;
            const OaNode *nd = &g_oai.node[c->oa.node];
            float ax[3][3], pos[3];
            for (int k = 0; k < 3; k++) { ax[0][k] = nd->lat[k]; ax[1][k] = nd->up[k]; ax[2][k] = nd->fwd[k]; }
            for (int k = 0; k < 3; k++) pos[k] = nd->pos[k] + nd->up[k] * (0.5f + c->p->half[1]);
            /* port: another car already on that spot (several AI cars reset onto the same node, e.g. a Factory
               Driver start off the graph) -> step aside along the node's lateral axis; coincident boxes give NaN */
            static const float side[5] = {0, 2.6f, -2.6f, 5.2f, -5.2f};
            for (int s = 0; s < 5; s++) {
                float q[3];
                for (int k = 0; k < 3; k++) q[k] = pos[k] + nd->lat[k] * side[s];
                int busy = 0;
                for (int j = 0; j < n && !busy; j++) {
                    const OCar *o = &vp[j]->oc;
                    if (vp[j] == c) continue;
                    float dx = o->pos[0] - q[0], dz = o->pos[2] - q[2];
                    busy = dx * dx + dz * dz < 2.4f * 2.4f && fabsf(o->pos[1] - q[1]) < 3.0f;
                }
                if (!busy || s == 4) { memcpy(pos, q, sizeof(q)); break; }
            }
            place_orig(c, t, pos, ax, -1);
            continue;
        }
        /* damage: original zones (impact_by_direction: 1 front, 0/2 front left/right, 7/3 left/right, 6/4 rear
           left/right, 5 rear, 8 roof) -> front, rear, left, right of the visual model. The increase of this
           step becomes an impact for damage_hit, scaled so 100 original points = a fully dented zone. */
        static const int8_t zmap[4][3] = {{0, 1, 2}, {4, 5, 6}, {6, 7, 0}, {2, 3, 4}};
        for (int z = 0; z < 4; z++) {
            float inc = 0;
            for (int k = 0; k < 3; k++) {
                float dz = o->damage[zmap[z][k]] - dmg_before[i][zmap[z][k]];
                if (dz > inc) inc = dz;
            }
            if (inc > 0) {
                float dv = 2.5f + inc * 0.25f;   /* 100 damage points = a fully dented zone (25 m/s) */
                if (dv > c->hit[z]) c->hit[z] = dv;
            }
        }
        if (o->impact_max > 0) {
            float s = o->impact_max * 0.15f;   /* crash sound: impact strength ~ 3 x m/s */
            if (s > c->impact) c->impact = s;
        }
        /* barrier contact: wall_time runs while contacts keep coming (scrape sound, AI reset) */
        if (o->edge_contacts) { c->wall_time += 1.0f / 64; c->wall_gap = 0; }
        else if ((c->wall_gap += 1.0f / 64) > 0.3f) c->wall_time = 0;
        /* Car_ResetWatch 0x40f740 (32 Hz, from Car_ContactEffectsTick 0x410280; prsche-disasm race/reset.rs): a car
           without a track surface under it (support polygon with a surface nibble: exits that run out, the area
           beyond the barriers), with its node's up turned away, or rolled, arms the 0xc0-tick timer; without a surface
           it runs down 9 per tick (0.67 s). When it expires while the car is tilted (ground normal . car up <= 0.75)
           or its controls are cut, and the car is not fine (0x40f5cd), the car goes back to the track
           (Car_ResetToTrack 0x40f540; ours: the nearest centre-line slice). */
        if ((c->watch_phase ^= 1) && !o->field_b50 && o->active_7f) {
            const float *nu = g_oai.nnodes ? g_oai.node[c->oa.node].up : NULL;
            float node_up = nu ? nu[0] * o->ax[1][0] + nu[1] * o->ax[1][1] + nu[2] * o->ax[1][2] : 1.0f;
            int t0 = c->watch_timer, reset = 0;
            if (t0 > 0) {
                c->watch_timer = o->surface_464 == 0 ? t0 - 9 : t0 - 1;
                if (o->ground_up_3a0 <= 0.75f || o->start_db0 == 0) {
                    if (c->watch_timer < 1) {
                        c->watch_timer = 0;
                        int fine = node_up > 0.75f && o->ang[0] < 1.0f && o->ang[2] < 1.0f && o->surface_464 != 0 &&
                                   !o->body.missing && o->wheels_off_418 < 6 && o->height_424 < 1.0f;
                        reset = !fine;
                    }
                } else c->watch_timer = 0;
            }
            if (c->watch_timer < 1 && (node_up < 0.1f || o->surface_464 == 0)) c->watch_timer = 0xc0;
            if (reset) {
                c->watch_timer = 0;
                g_resets++;
                if (g_oai.nnodes) {   /* Car_PlaceOnNode 0x49b090: the locator node, facing along it */
                    const OaNode *nd = &g_oai.node[c->oa.node];
                    float ax[3][3], pos[3];
                    for (int k = 0; k < 3; k++) { ax[0][k] = nd->lat[k]; ax[1][k] = nd->up[k]; ax[2][k] = nd->fwd[k]; }
                    for (int k = 0; k < 3; k++) pos[k] = nd->pos[k] + nd->up[k] * (0.5f + c->p->half[1]);
                    place_orig(c, t, pos, ax, -1);
                } else vehicle_place(c, t, g, c->path_idx > 3 && c->path_idx < t->npath - 4 ? c->path_idx : 4, 0);
                continue;
            }
        }
        /* laps: loop tracks wrap at the end of the centre line, point-to-point tracks restart at the start */
        int prev = c->path_idx;
        c->lat = path_track(t, &c->path_idx, c->px, c->pz, &c->path_frac);
        int np = t->npath;
        if (c->dir < 0) {
            if (c->path_idx <= 3) vehicle_place(c, t, g, np - 8, c->lat > 0 ? c->lat : 2.5f);
        } else if (g->loop && prev >= np - 3 && c->path_idx >= np - 2 && c->path_frac >= 1.0f) {
            c->path_idx = 0;
            c->laps++;
        } else if (g_oai_reverse && c->dir == 0) {
            /* backward: point-to-point races end at the start of the centre line */
            if (!g->loop && c->path_idx <= 3 && !c->finished && !g_free_roam && c->laps == 0) c->laps++;
        } else if (!g->loop && c->path_idx >= np - 4 && !c->finished && !g_free_roam) {
            c->laps++;
            float lat = c->lat;
            vehicle_place(c, t, g, 4, lat > 4 ? 4 : lat < -4 ? -4 : lat);
        }
        c->progress = (float)c->laps * np + c->path_idx + c->path_frac;
        /* race order as the original ranks it: laps + lap fraction on the node graph */
        if (g_oai.nnodes && c->dir == 0) c->progress = c->oa.progress * (float)np;
        /* fell through / far off / numerically broken: back to the centre line.
           Port safety net (the original only has Car_ResetWatch). Racers are measured against their locator node on
           the AI graph, which holds the alternative routes and shortcuts: measured against the main centre line
           (until 2026-12-12) every car taking a branch more than 60 m away from it was put back. */
        int bad = !isfinite(o->pos[0]) || !isfinite(o->pos[1]) || !isfinite(o->pos[2]) || !isfinite(o->vel[0]) ||
                  !isfinite(o->vel[2]) || !isfinite(o->ax[2][0]);
        if (!bad && !g_free_roam && g_oai.nnodes && c->dir == 0) continue;   /* checked on the graph above */
        float gh = t->path[c->path_idx].y;
        if (bad || (!g_free_roam && (c->py < gh - 15.0f || fabsf(c->lat) > 60.0f))) {
            if (bad) c->path_idx = c->path_idx > 0 && c->path_idx < np - 1 ? c->path_idx : 4;
            vehicle_place(c, t, g, c->path_idx, 0);
        }
    }
}

/* interpolated pose for the frame: px/py/pz/yaw and the axes used by vehicle_matrices.
   The original's attitude control (wheel_ground_and_attitude 0x499a70) sets pitch/roll rates at 32 Hz in
   corrective pushes; integrated at 64 Hz and shown at 60 (or 30) fps they beat into a fine 5..16 Hz shake that grows
   with speed and that every camera fixed to the body shows (the driver's view always shakes). The drawn attitude is
   therefore low-passed: up with 60 ms, forward with 25 ms (heading lags 0.6 degrees at 25 deg/s). Visual only, the
   simulation keeps its own state; a reset or a jump of more than ~25 degrees snaps. */
static void v3norm(float *a) {
    float l = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    if (l > 1e-6f) { a[0] /= l; a[1] /= l; a[2] /= l; }
}
void vehicles_interp(Vehicle *v, int n, float alpha, float dt) {
    if (alpha < 0) alpha = 0;
    if (alpha > 1) alpha = 1;
    float ku = dt > 0 ? 1.0f - expf(-dt / 0.060f) : 0, kf = dt > 0 ? 1.0f - expf(-dt / 0.025f) : 0;
    for (int i = 0; i < n; i++) {
        Vehicle *c = &v[i];
        for (int k = 0; k < 3; k++) {
            c->rpos[k] = c->ppos[k] + (c->cpos[k] - c->ppos[k]) * alpha;
            for (int j = 0; j < 3; j++) c->rax[k][j] = c->pax[k][j] + (c->cax[k][j] - c->pax[k][j]) * alpha;
        }
        float *U = c->rax[1], *F = c->rax[2];
        if (!c->s_ok || !isfinite(c->sup[0]) ||
            c->sup[0] * U[0] + c->sup[1] * U[1] + c->sup[2] * U[2] < 0.9f ||
            c->sfwd[0] * F[0] + c->sfwd[1] * F[1] + c->sfwd[2] * F[2] < 0.9f) {
            memcpy(c->sup, U, sizeof(c->sup));
            memcpy(c->sfwd, F, sizeof(c->sfwd));
            c->s_ok = 1;
        } else {
            for (int k = 0; k < 3; k++) {
                c->sup[k] += (U[k] - c->sup[k]) * ku;
                c->sfwd[k] += (F[k] - c->sfwd[k]) * kf;
            }
        }
        /* orthonormal frame: forward, up made perpendicular to it, side = up x forward with the old handedness */
        float f[3] = {c->sfwd[0], c->sfwd[1], c->sfwd[2]}, u[3] = {c->sup[0], c->sup[1], c->sup[2]};
        v3norm(f);
        float d = u[0] * f[0] + u[1] * f[1] + u[2] * f[2];
        for (int k = 0; k < 3; k++) u[k] -= f[k] * d;
        v3norm(u);
        float r[3] = {u[1] * f[2] - u[2] * f[1], u[2] * f[0] - u[0] * f[2], u[0] * f[1] - u[1] * f[0]};
        if (r[0] * c->rax[0][0] + r[1] * c->rax[0][1] + r[2] * c->rax[0][2] < 0) { r[0] = -r[0]; r[1] = -r[1]; r[2] = -r[2]; }
        /* keep the box centre where the physics has it: the pose's origin sits half a box height below it */
        float hy = c->p ? c->p->half[1] : 0;
        for (int k = 0; k < 3; k++) c->rpos[k] += (U[k] - u[k]) * hy;
        memcpy(c->rax[0], r, sizeof(r));
        memcpy(c->rax[1], u, sizeof(u));
        memcpy(c->rax[2], f, sizeof(f));
        c->px = c->rpos[0]; c->py = c->rpos[1]; c->pz = c->rpos[2];
        c->yaw = atan2f(c->rax[2][0], c->rax[2][2]);
        /* wheel travel: the dynamics step changes it at 32 Hz in jumps of up to 15 cm; drawn low-passed so the
           wheels do not shake (about 30 ms at 60 fps) */
        for (int k = 0; k < 4; k++) c->rcomp[k] += (c->comp[k] - c->rcomp[k]) * 0.4f;
    }
}

void vehicle_matrices(const Vehicle *v, float *b, float wheel[4][16]) {
    for (int k = 0; k < 3; k++) {
        b[k] = v->rax[0][k]; b[4 + k] = v->rax[1][k]; b[8 + k] = v->rax[2][k];
        b[12 + k] = v->rpos[k];
    }
    b[3] = b[7] = b[11] = 0;
    b[15] = 1;
    for (int i = 0; i < 4; i++) {
        const WheelGeo *w = &v->wg[i];
        float delta = i < 2 ? v->steer : 0;
        float sd = sinf(delta), cd = cosf(delta), ss = sinf(v->spin[i]), cs = cosf(v->spin[i]);
        /* R = Ry(delta) * Rx(spin) (columns) */
        float R[9] = {cd, 0, -sd, sd * ss, cs, cd * ss, sd * cs, -ss, cd * cs};
        float drop = v->rcomp[i];
        if (drop > 0.10f) drop = 0.10f;
        if (drop < -0.12f) drop = -0.12f;
        float cpos[3] = {w->x, w->hub_y, w->z};
        float tl[3];
        for (int a = 0; a < 3; a++) tl[a] = cpos[a] - (R[a] * cpos[0] + R[3 + a] * cpos[1] + R[6 + a] * cpos[2]);
        tl[1] += drop;
        float *o = wheel[i];
        for (int col = 0; col < 3; col++)
            for (int a = 0; a < 3; a++)
                o[col * 4 + a] = b[a] * R[col * 3] + b[4 + a] * R[col * 3 + 1] + b[8 + a] * R[col * 3 + 2];
        o[3] = o[7] = o[11] = 0;
        for (int a = 0; a < 3; a++) o[12 + a] = b[12 + a] + b[a] * tl[0] + b[4 + a] * tl[1] + b[8 + a] * tl[2];
        o[15] = 1;
    }
}
