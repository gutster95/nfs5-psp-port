/* AI driver: follows the centre line at a preferred lane (pure pursuit), plans its speed from the per-slice
 * curvature limits ahead (braking distance), overtakes slower cars ahead by changing lane, and resets itself
 * onto the road when stuck. It drives through the same physics as the player (throttle, brake, steering). */
#include <math.h>
#include "game.h"

#define GRAV 9.81f

static int wrap(const Track *t, const RoadGrid *g, int i) {
    int n = t->npath;
    if (g->loop) return ((i % n) + n) % n;
    return i < 0 ? 0 : i > n - 1 ? n - 1 : i;
}

void ai_drive(AiDriver *ai, Vehicle *v, int self, int n, const Track *t, const RoadGrid *g, float dt) {
    Vehicle *c = &v[self];
    const CarParams *p = c->p;
    float spd = c->speed;
    float mu = p->grip * ai->skill;

    /* ---- traffic: slower car ahead in our lane -> move to the freer side ---- */
    float want = ai->lane;
    for (int j = 0; j < n; j++) {
        if (j == self) continue;
        float ahead = (v[j].path_idx + v[j].path_frac) - (c->path_idx + c->path_frac);   /* slices */
        int oncoming = v[j].dir < 0;
        if (ahead <= 0 || ahead > (oncoming ? 9.0f : 5.0f)) continue;
        if (fabsf(v[j].lat - ai->lane_now) > 2.2f) continue;
        if (!oncoming && v[j].speed > spd - 1.0f && ahead > 1.5f) continue;
        want = v[j].lat > 0 ? v[j].lat - 3.2f : v[j].lat + 3.2f;
        break;
    }
    if (want > 4.5f) want = 4.5f;
    if (want < -4.5f) want = -4.5f;
    float dl = want - ai->lane_now, lr = 2.0f * dt;
    ai->lane_now += dl > lr ? lr : dl < -lr ? -lr : dl;

    /* ---- steering: pure pursuit to a point on the lane ahead ---- */
    float look = 7.0f + fabsf(spd) * 0.45f;
    int i = c->path_idx;
    float acc = -c->path_frac * g->slice_len[i];
    int k = i;
    while (acc < look && k - i < 40) { acc += g->slice_len[wrap(t, g, k)]; k++; }
    int j = wrap(t, g, k), j1 = wrap(t, g, k + 1);
    const PathPt *a = &t->path[j], *b = &t->path[j1];
    float fx = b->x - a->x, fz = b->z - a->z, fl = sqrtf(fx * fx + fz * fz);
    if (fl < 1e-3f) { fx = 0; fz = 1; fl = 1; }
    fx /= fl; fz /= fl;
    float tx = a->x + fz * ai->lane_now - c->px, tz = a->z - fx * ai->lane_now - c->pz;
    float sy = sinf(c->yaw), cy = cosf(c->yaw);
    float lx = tx * cy - tz * sy, lz = tx * sy + tz * cy;   /* target in the body frame: left, forward */
    float d2 = lx * lx + lz * lz;
    float curv = d2 > 1e-3f ? 2.0f * lx / d2 : 0;
    float delta = atanf(p->wheelbase * curv);
    float max_steer = 0.52f / (1.0f + fabsf(spd) * 0.045f);
    float st = delta / max_steer;
    /* damp the yaw rate a little against oscillation */
    st -= c->yaw_rate * 0.05f;
    c->steer_in = st > 1 ? 1 : st < -1 ? -1 : st;

    /* ---- speed: the lowest allowed speed over the braking distance ahead ---- */
    float decel = 0.8f * mu * GRAV;
    float horizon = spd * spd / (2.0f * decel) + 25.0f;
    float target = 95.0f, dist = -c->path_frac * g->slice_len[i];
    for (int s = 0; s < 80 && dist < horizon; s++) {
        int q = wrap(t, g, i + s);
        float vl = g->slice_vmax[q] * sqrtf(mu);
        float allow = sqrtf(vl * vl + 2.0f * decel * (dist > 0 ? dist : 0));
        if (allow < target) target = allow;
        dist += g->slice_len[q];
    }
    if (target < 8.0f) target = 8.0f;
    if (spd < target - 1.0f) { c->throttle = 1.0f; c->brake = 0; }
    else if (spd > target + 1.5f) { c->throttle = 0; c->brake = (spd - target) * 0.25f; if (c->brake > 1) c->brake = 1; }
    else { c->throttle = 0.45f; c->brake = 0; }
    /* traction: back off while the tyres slide */
    if (c->slip > 0.15f) c->throttle *= 0.5f;
    if (c->gear < 0) c->gear = 1;

    /* ---- stuck: not moving although trying, or scraping a wall for long -> back on the road ---- */
    if (fabsf(spd) < 1.5f && c->throttle > 0.4f) c->stuck_time += dt;
    else c->stuck_time = 0;
    if (c->stuck_time > 2.5f || c->wall_time > 3.0f) {
        vehicle_place(c, t, g, wrap(t, g, c->path_idx + 1), ai->lane);
    }
}

void traffic_drive(AiDriver *ai, Vehicle *v, int self, int n, const Track *t, const RoadGrid *g, float dt) {
    Vehicle *c = &v[self];
    const CarParams *p = c->p;
    float spd = c->speed;
    int d = c->dir < 0 ? -1 : 1;
    float lane = d > 0 ? -2.6f : 2.6f;   /* right-hand traffic: right of the centre line in the driving direction */
    ai->lane_now = lane;

    /* ---- steering: pure pursuit to a point on the lane ahead (along or against the centre line) ---- */
    float look = 7.0f + fabsf(spd) * 0.45f;
    int i = c->path_idx;
    float acc = d > 0 ? -c->path_frac * g->slice_len[i] : -(1.0f - c->path_frac) * g->slice_len[i];
    int k = i;
    while (acc < look && (k - i) * d < 40) { acc += g->slice_len[wrap(t, g, k)]; k += d; }
    int j = wrap(t, g, k), j1 = wrap(t, g, k + 1);
    if (j1 == j) j = wrap(t, g, k - 1);
    const PathPt *a = &t->path[j], *b = &t->path[j1 == j ? wrap(t, g, j + 1) : j1];
    float fx = b->x - a->x, fz = b->z - a->z, fl = sqrtf(fx * fx + fz * fz);
    if (fl < 1e-3f) { fx = 0; fz = 1; fl = 1; }
    fx /= fl; fz /= fl;
    float tx = a->x + fz * lane - c->px, tz = a->z - fx * lane - c->pz;
    float sy = sinf(c->yaw), cy = cosf(c->yaw);
    float lx = tx * cy - tz * sy, lz = tx * sy + tz * cy;
    float d2 = lx * lx + lz * lz;
    float curv = d2 > 1e-3f ? 2.0f * lx / d2 : 0;
    float delta = atanf(p->wheelbase * curv);
    float max_steer = 0.52f / (1.0f + fabsf(spd) * 0.045f);
    float st = delta / max_steer - c->yaw_rate * 0.05f;
    c->steer_in = st > 1 ? 1 : st < -1 ? -1 : st;

    /* ---- speed: cruising speed, curves (gently), the car ahead in the same lane ---- */
    float mu = p->grip * 0.6f, decel = 0.5f * mu * GRAV;
    float target = ai->cruise, dist = 0;
    for (int s = 0; s < 30; s++) {
        int q = wrap(t, g, i + s * d);
        float vl = g->slice_vmax[q] * sqrtf(mu);
        float allow = sqrtf(vl * vl + 2.0f * decel * dist);
        if (allow < target) target = allow;
        dist += g->slice_len[q];
    }
    float pos = c->path_idx + c->path_frac;
    for (int o = 0; o < n; o++) {
        if (o == self) continue;
        float ahead = ((v[o].path_idx + v[o].path_frac) - pos) * d;   /* slices in our direction */
        if (ahead <= 0 || ahead > 5.0f || fabsf(v[o].lat - lane) > 2.0f) continue;
        float follow = (ahead - 1.2f) * 6.0f;   /* metres to keep */
        float vo = (v[o].dir < 0 ? -1 : 1) == d ? v[o].speed : 0;
        float lim = vo + (follow > 0 ? follow * 0.5f : 0) - 1.0f;
        if (lim < target) target = lim < 0 ? 0 : lim;
    }
    if (spd < target - 1.0f) { c->throttle = 0.6f; c->brake = 0; }
    else if (spd > target + 1.0f) { c->throttle = 0; c->brake = (spd - target) * 0.3f; if (c->brake > 1) c->brake = 1; }
    else { c->throttle = 0.3f; c->brake = 0; }
    if (c->gear < 0) c->gear = 1;

    /* ---- stuck or wrecked: back on its lane a bit further on ---- */
    if (fabsf(spd) < 1.0f && target > 3.0f) c->stuck_time += dt;
    else c->stuck_time = 0;
    if (c->stuck_time > 4.0f || c->wall_time > 3.0f) vehicle_place(c, t, g, wrap(t, g, c->path_idx + 2 * d), lane);
}
