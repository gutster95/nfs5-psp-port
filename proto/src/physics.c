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
float g_phys_alpha = 1.0f;
int g_upshifts, g_downshifts, g_hunts;
const Vehicle *g_air_car;
float g_air_max;

static float rd_f(const uint8_t *d, int o) { float f; memcpy(&f, d + o, 4); return f; }

int physics_load_track(const char *col_path, int autobahn) {
    oworld_free(&g_oworld);
    int e = oworld_load(&g_oworld, col_path);
    g_oworld.autobahn = autobahn;
    return e;
}

/* .sim (the game's record) + .phy (converter: box, body points, model name) */
void car_params_load(CarParams *p, const char *sim_path, int manual) {
    uint8_t d[328];
    memset(p, 0, sizeof(*p));
    FILE *f = fopen(sim_path, "rb");
    int ok = f && fread(d, 1, 328, f) == 328;
    if (f) fclose(f);
    if (!ok) memset(d, 0, sizeof(d));
    memcpy(p->name, d, 39);
    p->mass = rd_f(d, 64);
    p->wheelbase = rd_f(d, 68) * 0.001f;
    p->redline = rd_f(d, 148);
    if (!(p->redline > 3000)) p->redline = 6000;
    /* .phy next to the .sim */
    char phy[320];
    snprintf(phy, sizeof(phy), "%s", sim_path);
    char *dot = strrchr(phy, '.');
    if (dot) strcpy(dot, ".phy");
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
    ospecs_derive(&p->os, d, p->model, manual);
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

void vehicle_place(Vehicle *v, const Track *t, const RoadGrid *g, int slice, float lat) {
    (void)g;
    if (slice < 0) slice = 0;
    if (slice > t->npath - 2) slice = t->npath - 2;
    const PathPt *a = &t->path[slice], *b = &t->path[slice + 1];
    float fx = b->x - a->x, fz = b->z - a->z, l = sqrtf(fx * fx + fz * fz);
    if (l < 1e-3f) { fx = 0; fz = 1; l = 1; }
    fx /= l; fz /= l;
    float rx = a->x + fz * lat, rz = a->z - fx * lat;   /* render space */
    if (v->dir < 0) { fx = -fx; fz = -fz; }
    const CarParams *p = v->p;
    OCar *c = &v->oc;
    if (c->s != &p->os) ocar_init(c, &p->os, p->half, (const float (*)[3])p->pts, p->npts, v->dir == 0);
    /* original world: x negated; axes R, U, F (left-handed: R = U x F) */
    float F[3] = {-fx, 0, fz}, U[3] = {0, 1, 0};
    float R[3] = {U[1] * F[2] - U[2] * F[1], U[2] * F[0] - U[0] * F[2], U[0] * F[1] - U[1] * F[0]};
    float ax[3][3] = {{R[0], R[1], R[2]}, {0, 1, 0}, {F[0], F[1], F[2]}};
    float pos[3] = {-rx, a->y + p->half[1] + 0.3f, rz};
    ocar_reset_drive(c);
    ocar_place(c, &g_oworld, pos, ax);
    c->start_db0 = 0x40;
    v->yaw = atan2f(fx, fz);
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
    v->path_idx = slice;
    v->path_frac = 0;
    v->lat = lat;
    v->progress = (float)v->laps * t->npath + slice;
}

void vehicles_race_start(Vehicle *v, int n) {
    static OCar *cars[MAX_CARS];
    for (int i = 0; i < n && i < MAX_CARS; i++) cars[i] = &v[i].oc;
    orig_seed(8165);
    orig_race_start(cars, n);
}

static uint8_t pedal(float x) {
    if (!(x > 0)) return 0;
    if (x >= 1) return 254;
    return (uint8_t)(x * 254.0f);
}

void vehicles_step(Vehicle *v, int n, const Track *t, const RoadGrid *g, float h) {
    (void)h;
    static OCar *cars[MAX_CARS];
    for (int i = 0; i < n; i++) {
        Vehicle *e = &v[i];
        OCar *c = &e->oc;
        cars[i] = c;
        /* Car_ReadInputs: the 32 Hz queue reads the latest input word */
        c->ai_da8 = e->ai;
        c->auto_box = e->manual ? 0 : 1;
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
    for (int i = 0; i < n; i++) memcpy(dmg_before[i], v[i].oc.damage, sizeof(dmg_before[i]));
    orig_step(cars, n, &g_oworld);
    for (int i = 0; i < n; i++) {
        Vehicle *c = &v[i];
        OCar *o = &c->oc;
        sync(c);
        /* damage: original zones 0..7 around the body (0 front right .. 7 right, 8 roof) -> front, rear, left,
           right of the visual model; the increase of this step as an impact strength in m/s */
        static const int8_t zmap[4][3] = {{0, 1, 2}, {4, 5, 6}, {2, 3, 4}, {6, 7, 0}};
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
        /* laps: loop tracks wrap at the end of the centre line, point-to-point tracks restart at the start */
        int prev = c->path_idx;
        c->lat = path_track(t, &c->path_idx, c->px, c->pz, &c->path_frac);
        int np = t->npath;
        if (c->dir < 0) {
            if (c->path_idx <= 3) vehicle_place(c, t, g, np - 8, c->lat > 0 ? c->lat : 2.5f);
        } else if (g->loop && prev >= np - 3 && c->path_idx >= np - 2 && c->path_frac >= 1.0f) {
            c->path_idx = 0;
            c->laps++;
        } else if (!g->loop && c->path_idx >= np - 4) {
            c->laps++;
            float lat = c->lat;
            vehicle_place(c, t, g, 4, lat > 4 ? 4 : lat < -4 ? -4 : lat);
        }
        c->progress = (float)c->laps * np + c->path_idx + c->path_frac;
        /* fell through / far off / numerically broken: back to the centre line */
        float gh = t->path[c->path_idx].y;
        int bad = !isfinite(o->pos[0]) || !isfinite(o->pos[1]) || !isfinite(o->pos[2]) || !isfinite(o->vel[0]) ||
                  !isfinite(o->vel[2]) || !isfinite(o->ax[2][0]);
        if (bad || c->py < gh - 15.0f || fabsf(c->lat) > 60.0f) {
            if (bad) c->path_idx = c->path_idx > 0 && c->path_idx < np - 1 ? c->path_idx : 4;
            vehicle_place(c, t, g, c->path_idx, 0);
        }
    }
}

/* interpolated pose for the frame: px/py/pz/yaw and the axes used by vehicle_matrices */
void vehicles_interp(Vehicle *v, int n, float alpha) {
    if (alpha < 0) alpha = 0;
    if (alpha > 1) alpha = 1;
    for (int i = 0; i < n; i++) {
        Vehicle *c = &v[i];
        for (int k = 0; k < 3; k++) {
            c->rpos[k] = c->ppos[k] + (c->cpos[k] - c->ppos[k]) * alpha;
            for (int j = 0; j < 3; j++) c->rax[k][j] = c->pax[k][j] + (c->cax[k][j] - c->pax[k][j]) * alpha;
        }
        c->px = c->rpos[0]; c->py = c->rpos[1]; c->pz = c->rpos[2];
        c->yaw = atan2f(c->rax[2][0], c->rax[2][2]);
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
        float drop = v->comp[i];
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
