/* Vehicle physics: a 4-wheel model with spring/damper suspension on the road mesh (ground queries per wheel),
 * load transfer, a slip-based tyre model with a friction circle, implicit wheel spin, engine torque curve,
 * automatic gearbox, brakes, aerodynamic drag, slope gravity, road-edge walls and car-to-car collisions.
 *
 * Parameters come from the game's .sim records (GameData/Simulation/CarData): mass, wheelbase, weight
 * distribution, gear ratios, final drive, torque curve (lb-ft per 500 rpm), redline, top speed, tyre size.
 * Body frame: x left, y up, z forward (the car model's frame). Yaw turns forward (+z) toward +x.
 */
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "game.h"

#define GRAV 9.81f
#define LBFT 1.3558f
#define IW 1.2f            /* wheel + brake disc inertia, kg m^2 */
#define SUSP_HZ 1.6f
#define SUSP_ZETA 0.35f
#define H_CG 0.45f

static float rd_f(const uint8_t *d, int o) { float f; memcpy(&f, d + o, 4); return f; }
static uint32_t rd_u(const uint8_t *d, int o) { uint32_t u; memcpy(&u, d + o, 4); return u; }

void car_params_load(CarParams *p, const char *sim_path) {
    uint8_t d[328];
    memset(p, 0, sizeof(*p));
    FILE *f = fopen(sim_path, "rb");
    int ok = f && fread(d, 1, 328, f) == 328;
    if (f) fclose(f);
    if (ok) {
        memcpy(p->name, d, 39);
        p->mass = rd_f(d, 64);
        p->wheelbase = rd_f(d, 68) * 0.001f;
        p->ngears = (int)rd_u(d, 80);
        p->front_drive = rd_f(d, 92) * 0.01f;
        p->reverse = fabsf(rd_f(d, 96));
        for (int i = 0; i < 6; i++) p->gear[i] = rd_f(d, 104 + i * 4);
        p->final_drive = rd_f(d, 128);
        float tw = rd_f(d, 132), ta = rd_f(d, 136), rim = rd_f(d, 140);
        p->tyre_r = rim * 0.0127f + tw * ta * 1e-5f;
        p->top_speed = rd_f(d, 144) * 0.44704f;
        p->redline = rd_f(d, 148);
        for (int i = 0; i < 21; i++) {
            float t = rd_f(d, 156 + i * 4);
            if (t <= 0) break;
            p->torque[i] = t * LBFT;
            p->ntorque = i + 1;
        }
        p->cg_front = rd_f(d, 240) * 0.01f;
        p->grip = 1.0f + (tw - 160.0f) * 0.0012f;
    }
    /* sanity defaults (also for a missing file) */
    if (!(p->mass > 300 && p->mass < 5000)) p->mass = 1300;
    if (!(p->wheelbase > 1.5f && p->wheelbase < 4.0f)) p->wheelbase = 2.3f;
    if (p->ngears < 1 || p->ngears > 6) {
        static const float g[] = {3.5f, 2.1f, 1.5f, 1.2f, 1.0f};
        p->ngears = 5;
        memcpy(p->gear, g, sizeof(g));
    }
    if (!(p->reverse > 1)) p->reverse = 3.2f;
    if (!(p->final_drive > 1)) p->final_drive = 3.9f;
    if (!(p->redline > 3000)) p->redline = 6000;
    if (p->ntorque < 4) {
        for (int i = 0; i < 14; i++) p->torque[i] = 150 + 60 * sinf(i * 0.25f);
        p->ntorque = 14;
    }
    if (!(p->top_speed > 20)) p->top_speed = 55;
    if (!(p->cg_front > 0.3f && p->cg_front < 0.7f)) p->cg_front = 0.45f;
    if (!(p->front_drive >= 0 && p->front_drive <= 1)) p->front_drive = 0;
    if (!(p->grip > 0.8f && p->grip < 1.4f)) p->grip = 1.0f;
    /* derived */
    float pmax = 0;
    for (int i = 0; i < p->ntorque; i++) {
        float rpm = i * 500.0f;
        if (rpm > p->redline) break;
        float pw = p->torque[i] * rpm * 6.2831853f / 60.0f;
        if (pw > pmax) pmax = pw;
    }
    p->max_power = pmax;
    p->drag_k = pmax * 0.92f / (p->top_speed * p->top_speed * p->top_speed);
    p->iz = p->mass * p->wheelbase * p->wheelbase * 0.30f;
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

void vehicle_place(Vehicle *v, const Track *t, const RoadGrid *g, int slice, float lat) {
    const CarParams *p = v->p;
    WheelGeo wg[4];
    memcpy(wg, v->wg, sizeof(wg));
    int laps = v->laps, dir = v->dir;
    memset(v, 0, sizeof(*v));
    v->dir = dir;
    v->p = p;
    memcpy(v->wg, wg, sizeof(wg));
    v->laps = laps;
    if (slice < 0) slice = 0;
    if (slice > t->npath - 2) slice = t->npath - 2;
    const PathPt *a = &t->path[slice], *b = &t->path[slice + 1];
    float fx = b->x - a->x, fz = b->z - a->z, l = sqrtf(fx * fx + fz * fz);
    if (l < 1e-3f) { fx = 0; fz = 1; l = 1; }
    fx /= l; fz /= l;
    v->px = a->x + fz * lat;
    v->pz = a->z - fx * lat;
    v->yaw = atan2f(fx, fz) + (dir < 0 ? 3.14159265f : 0);
    float h, n[3];
    v->py = road_ground(g, v->px, a->y + 2.0f, v->pz, &h, n, NULL) ? h : a->y;
    for (int i = 0; i < 4; i++) { v->ground_h[i] = v->py; v->on_road[i] = 1; }
    v->gear = 1;
    v->rpm = 1000;
    v->path_idx = slice;
    v->lat = lat;
    v->progress = (float)laps * t->npath + slice;
}

#define OFFROAD_GRIP 0.70f   /* friction on terrain relative to the road */

int g_upshifts, g_downshifts, g_hunts;   /* statistics: hunts = downshift < 1 s after an upshift */

static float engine_torque(const CarParams *p, float rpm) {
    float x = rpm / 500.0f;
    if (x < 0) x = 0;
    int i = (int)x;
    if (i >= p->ntorque - 1) return p->torque[p->ntorque - 1];
    float f = x - i;
    return p->torque[i] + (p->torque[i + 1] - p->torque[i]) * f;
}

static void step_one(Vehicle *v, const RoadGrid *g, float h) {
    const CarParams *p = v->p;
    float m = p->mass;
    float sy = sinf(v->yaw), cy = cosf(v->yaw);
    /* body-frame velocity: forward (sy, cy), left (cy, -sy) */
    float vf = v->vx * sy + v->vz * cy, vl = v->vx * cy - v->vz * sy;
    v->speed = vf;

    /* steering: less lock at speed, rate limited */
    float spd = fabsf(vf);
    float max_steer = 0.52f / (1.0f + spd * 0.045f);
    float target = v->steer_in * max_steer, rate = 2.5f * h;
    float ds = target - v->steer;
    v->steer += ds > rate ? rate : ds < -rate ? -rate : ds;

    /* drivetrain */
    int rev = v->gear < 0;
    float ratio = (rev ? -p->reverse : p->gear[v->gear - 1]) * p->final_drive;
    float fd = p->front_drive;
    float wdrive;
    if (fd <= 0) wdrive = (v->w[2] + v->w[3]) * 0.5f;
    else if (fd >= 1) wdrive = (v->w[0] + v->w[1]) * 0.5f;
    else wdrive = (v->w[0] + v->w[1] + v->w[2] + v->w[3]) * 0.25f;
    float rpm_w = wdrive * ratio * 9.5493f;   /* rad/s -> rpm */
    float throttle = v->throttle;
    /* slipping clutch below 1.5x idle in the low gears */
    float rpm = rpm_w;
    float clutch_rpm = 900.0f + throttle * 2600.0f;
    if ((v->gear == 1 || rev) && rpm < clutch_rpm) rpm = clutch_rpm;
    if (rpm < 900.0f) rpm = 900.0f;
    v->rpm += (rpm - v->rpm) * 0.5f;
    float te;
    v->gear_time += h;
    if (v->shift_timer > 0) { v->shift_timer -= h; te = 0; }
    else if (rpm > p->redline * 1.02f) te = 0;
    else if (throttle > 0.02f) te = throttle * engine_torque(p, rpm);
    else te = -0.12f * engine_torque(p, rpm) * rpm / p->redline;
    float t_axle = te * ratio * 0.85f;
    float tdrive[4];
    tdrive[0] = tdrive[1] = t_axle * fd * 0.5f;
    tdrive[2] = tdrive[3] = t_axle * (1.0f - fd) * 0.5f;

    /* automatic gearbox: decides on the road speed, not on the driven wheels. With wheel spin in 1st the wheel
       rpm reached the shift point long before the car did; after the upshift the wheels gripped, the rpm fell below
       the downshift point and the box hunted 1-2-1-2 with a torque cut on every shift. */
    float rpm_road = spd / p->tyre_r * ratio * 9.5493f;
    if (!rev && v->shift_timer <= 0) {
        if (v->gear < p->ngears &&
            (rpm_road > p->redline * 0.95f || (rpm_w > p->redline * 0.96f && rpm_road > p->redline * 0.85f))) {
            v->gear++; v->shift_timer = 0.22f; v->gear_time = 0; g_upshifts++;
        } else if (v->gear > 1) {
            float lower = rpm_road * p->gear[v->gear - 2] / p->gear[v->gear - 1];
            if (v->gear_time > 1.0f && lower < p->redline * 0.78f && rpm_road < p->redline * 0.45f) {
                if (v->gear_time < 1.0f) g_hunts++;
                v->gear--; v->shift_timer = 0.15f; v->gear_time = 0; g_downshifts++;
            }
        }
    }

    float bt = v->brake * p->mass * GRAV * 0.33f * p->grip;   /* total brake torque scale per wheel radius */

    /* suspension, ground and tyres */
    float k = m * 0.25f * (6.2831853f * SUSP_HZ) * (6.2831853f * SUSP_HZ);
    float c = 2.0f * SUSP_ZETA * sqrtf(k * m * 0.25f);
    float sag0 = m * 0.25f * GRAV / k;
    float fy_sum = 0, fz_sum = 0, fx_sum = 0, tq_yaw = 0, tq_pitch = 0, tq_roll = 0, fvert = 0;
    float nsum[3] = {0, 0, 0};
    int contacts = 0;
    float slip = 0;
    float mu = p->grip * 1.05f;
    for (int i = 0; i < 4; i++) {
        const WheelGeo *w = &v->wg[i];
        float wx = v->px + cy * w->x + sy * w->z;
        float wz = v->pz - sy * w->x + cy * w->z;
        float attach = v->py + w->z * v->pitch + w->x * v->roll;
        float gh, n[3] = {0, 1, 0};
        int surf = 0;
        if (road_ground(g, wx, attach + 1.0f, wz, &gh, n, &surf)) {
            v->on_road[i] = 1;
            v->ground_h[i] = gh;
        } else {
            v->on_road[i] = 0;
            gh = v->ground_h[i];
            surf = 1;
        }
        v->surf[i] = surf;
        float d = gh - attach;
        float rate = (d - v->comp[i]) / h;
        v->comp[i] = d;
        float fs = 0;
        if (d + sag0 > 0) {
            fs = k * (d + sag0) + c * rate;
            if (d > 0.10f) fs += k * 8.0f * (d - 0.10f);
            if (fs < 0) fs = 0;
        }
        fvert += fs;
        tq_pitch += fs * w->z;
        tq_roll += fs * w->x;
        if (fs <= 0) continue;
        contacts++;
        nsum[0] += n[0]; nsum[1] += n[1]; nsum[2] += n[2];

        /* tyre */
        float delta = i < 2 ? v->steer : 0;
        float sd = sinf(delta), cd = cosf(delta);
        float vli = vl + v->yaw_rate * w->z, vfi = vf - v->yaw_rate * w->x;
        float u = vfi * cd + vli * sd, s = vli * cd - vfi * sd;
        float D = fabsf(u) > 2.0f ? fabsf(u) : 2.0f;
        float N = fs;
        float ck = 11.0f * N, ca = 9.0f * N;
        float r = w->radius;
        float tb = bt * r * (i < 2 ? 0.32f : 0.18f);
        float w0 = v->w[i];
        float tbrake = w0 > 0.5f ? -tb : w0 < -0.5f ? tb : 0;
        float w1 = (w0 + h / IW * (tdrive[i] + tbrake + r * ck * u / D)) / (1.0f + h * r * r * ck / (IW * D));
        if (tb > 0 && ((w0 > 0 && w1 < 0) || (w0 < 0 && w1 > 0) || (w0 == 0))) {
            /* locked by the brake unless the drive overcomes it */
            if (fabsf(tdrive[i]) < tb) w1 = 0;
        }
        float fx = ck * (w1 * r - u) / D;
        float fy = -ca * s / D;
        /* off-road grip; slopes steeper than ~35 deg (normal y < 0.82) lose grip down to 20 % at 60 deg */
        float steep = (n[1] - 0.5f) * (1.0f / 0.32f);
        steep = steep > 1 ? 1 : steep < 0.2f ? 0.2f : steep;
        float fmax = (surf ? mu * OFFROAD_GRIP * steep : mu) * N;
        float f2 = fx * fx + fy * fy;
        if (f2 > fmax * fmax) {
            float sc = fmax / sqrtf(f2);
            fx *= sc; fy *= sc;
            slip += 1.0f - sc;
            /* saturated: the wheel turns freely under drive/brake and the limited road force */
            w1 = w0 + h / IW * (tdrive[i] + tbrake - r * fx);
            if (tb > 0 && fabsf(tdrive[i]) < tb && ((w0 > 0) != (w1 > 0))) w1 = 0;
        }
        v->w[i] = w1;
        /* to the body frame */
        float bx = fx * sd + fy * cd, bz = fx * cd - fy * sd;
        fy_sum += bx;
        fz_sum += bz;
        tq_yaw += w->z * bx - w->x * bz;
        fx_sum += bz;
    }
    v->slip = slip * 0.25f;
    for (int i = 0; i < 4; i++) v->spin[i] += v->w[i] * h;

    /* load transfer from the tyre forces acting below the centre of gravity */
    tq_pitch += H_CG * fz_sum;
    tq_roll += H_CG * fy_sum;

    /* planar motion */
    float speed2 = v->vx * v->vx + v->vz * v->vz, sp = sqrtf(speed2);
    float af = fz_sum / m, al = fy_sum / m;
    float ax = af * sy + al * cy, az = af * cy - al * sy;
    if (sp > 0.01f) {
        int offroad = v->surf[0] + v->surf[1] + v->surf[2] + v->surf[3];
        /* rolling resistance; grass/gravel/dirt adds a speed-dependent part */
        float roll = contacts ? (0.012f + offroad * 0.25f * (0.03f + 0.0025f * sp)) * m * GRAV : 0;
        float drag = p->drag_k * speed2 + roll;
        ax -= drag / m * v->vx / sp;
        az -= drag / m * v->vz / sp;
    }
    if (contacts) {
        float ny = nsum[1] / contacts;
        ax += GRAV * ny * nsum[0] / contacts;
        az += GRAV * ny * nsum[2] / contacts;
    }
    v->vx += ax * h;
    v->vz += az * h;
    v->yaw_rate += tq_yaw / p->iz * h;
    if (!contacts) v->yaw_rate *= 0.995f;
    v->yaw += v->yaw_rate * h;
    v->px += v->vx * h;
    v->pz += v->vz * h;
    /* vertical, pitch, roll */
    v->vy += (fvert / m - GRAV) * h;
    v->py += v->vy * h;
    float ip = m * 0.55f, ir = m * 0.25f;
    v->pitch_rate += tq_pitch / ip * h;
    v->roll_rate += tq_roll / ir * h;
    v->pitch_rate *= 0.995f;
    v->roll_rate *= 0.995f;
    v->pitch += v->pitch_rate * h;
    v->roll += v->roll_rate * h;
    if (v->pitch > 0.5f) { v->pitch = 0.5f; v->pitch_rate = 0; }
    if (v->pitch < -0.5f) { v->pitch = -0.5f; v->pitch_rate = 0; }
    if (v->roll > 0.4f) { v->roll = 0.4f; v->roll_rate = 0; }
    if (v->roll < -0.4f) { v->roll = -0.4f; v->roll_rate = 0; }
}

static void add_hit(Vehicle *v, float dx, float dz, float dv);
#define BODY_R 0.95f       /* the body as two circles (front and rear half) against wall segments */
#define BODY_OFF 1.15f
#define WALL_BOUNCE 0.15f
#define WALL_FRICTION 0.35f

/* walls from the track geometry (cliffs, barriers, kerbs, buildings). Without any ground below (left the
   corridor) the old fallback pushes the car back towards the centre line. */
static void walls(Vehicle *v, const Track *t, const RoadGrid *g, float h) {
    float sy = sinf(v->yaw), cy = cosf(v->yaw);
    int touched = 0;
    for (int k = 0; k < 2; k++) {
        float o = k ? -BODY_OFF : BODY_OFF;
        float rx = sy * o, rz = cy * o;
        float nx, nz, pen;
        if (!road_wall(g, v->px + rx, v->pz + rz, BODY_R, v->py + 0.25f, v->py + 1.3f, &nx, &nz, &pen)) continue;
        touched = 1;
        v->px += nx * pen;
        v->pz += nz * pen;
        /* velocity of the contact point: body + yaw (w x r, y axis: (w*rz, -w*rx)) */
        float cvx = v->vx + v->yaw_rate * rz, cvz = v->vz - v->yaw_rate * rx;
        float vn = cvx * nx + cvz * nz;
        if (vn >= 0) continue;
        float dv = -vn * (1.0f + WALL_BOUNCE);
        /* friction along the wall, at most stopping the sliding */
        float tx = -nz, tz = nx, vt = cvx * tx + cvz * tz;
        float ft = WALL_FRICTION * dv;
        if (ft > fabsf(vt)) ft = fabsf(vt);
        if (vt > 0) ft = -ft;
        float jx = nx * dv + tx * ft, jz = nz * dv + tz * ft;   /* velocity change of the contact */
        v->vx += jx;
        v->vz += jz;
        /* r x J (y component = rz*Jx - rx*Jz): spin from an off-centre hit */
        float m = v->p->mass;
        v->yaw_rate += (rz * jx - rx * jz) * m / v->p->iz * 0.5f;
        add_hit(v, -nx, -nz, dv);
    }
    if (touched) { v->wall_time += h; return; }

    int off = 0;
    for (int i = 0; i < 4; i++) off += !v->on_road[i];
    if (off < 4 || fabsf(v->lat) < 3.0f) { v->wall_time = 0; return; }
    int i = v->path_idx;
    float dx = t->path[i + 1].x - t->path[i].x, dz = t->path[i + 1].z - t->path[i].z;
    float l = sqrtf(dx * dx + dz * dz);
    if (l < 1e-3f) return;
    dx /= l; dz /= l;
    float ox = dz, oz = -dx;                  /* left */
    if (v->lat < 0) { ox = -ox; oz = -oz; }   /* outward */
    float vo = v->vx * ox + v->vz * oz;
    if (vo > 0) {
        add_hit(v, ox, oz, vo * 1.3f);
        v->vx -= ox * vo * 1.3f;
        v->vz -= oz * vo * 1.3f;
        v->yaw_rate *= 0.8f;
    }
    v->px -= ox * 8.0f * h;
    v->pz -= oz * 8.0f * h;
    v->wall_time += h;
}

/* impact of dv (m/s) from world direction (dx, dz) -> zone of the body (front, rear, left, right) */
static void add_hit(Vehicle *v, float dx, float dz, float dv) {
    float sy = sinf(v->yaw), cy = cosf(v->yaw);
    float f = dx * sy + dz * cy, l = dx * cy - dz * sy;
    int z = fabsf(f) > fabsf(l) * 1.4f ? (f > 0 ? 0 : 1) : (l > 0 ? 2 : 3);
    v->hit[z] += dv;
}

/* cars as two circles each (front and rear half) */
static void collide_pair(Vehicle *a, Vehicle *b) {
    const float R = 1.0f, OFF = 1.0f;
    float sa = sinf(a->yaw), ca = cosf(a->yaw), sb = sinf(b->yaw), cb = cosf(b->yaw);
    for (int i = 0; i < 2; i++)
        for (int j = 0; j < 2; j++) {
            float oa = i ? -OFF : OFF, ob = j ? -OFF : OFF;
            float ax = a->px + sa * oa, az = a->pz + ca * oa;
            float bx = b->px + sb * ob, bz = b->pz + cb * ob;
            float dx = bx - ax, dz = bz - az, d2 = dx * dx + dz * dz;
            if (d2 >= 4 * R * R || d2 < 1e-6f) continue;
            if (fabsf(a->py - b->py) > 2.0f) continue;
            float d = sqrtf(d2), nx = dx / d, nz = dz / d, pen = 2 * R - d;
            float ma = a->p->mass, mb = b->p->mass, wa = mb / (ma + mb), wb = ma / (ma + mb);
            a->px -= nx * pen * wa; a->pz -= nz * pen * wa;
            b->px += nx * pen * wb; b->pz += nz * pen * wb;
            float vr = (b->vx - a->vx) * nx + (b->vz - a->vz) * nz;
            if (vr >= 0) continue;
            float jimp = -(1.0f + 0.3f) * vr / (1.0f / ma + 1.0f / mb);
            a->vx -= nx * jimp / ma; a->vz -= nz * jimp / ma;
            b->vx += nx * jimp / mb; b->vz += nz * jimp / mb;
            add_hit(a, nx, nz, jimp / ma);
            add_hit(b, -nx, -nz, jimp / mb);
            /* yaw from the off-centre contact: r x F (y component = z*Fx - x*Fz) */
            float rax = sa * oa, raz = ca * oa, rbx = sb * ob, rbz = cb * ob;
            a->yaw_rate += (raz * (-nx * jimp) - rax * (-nz * jimp)) / a->p->iz * 0.5f;
            b->yaw_rate += (rbz * (nx * jimp) - rbx * (nz * jimp)) / b->p->iz * 0.5f;
        }
}

void vehicles_step(Vehicle *v, int n, const Track *t, const RoadGrid *g, float h) {
    for (int i = 0; i < n; i++) step_one(&v[i], g, h);
    for (int i = 0; i < n; i++)
        for (int j = i + 1; j < n; j++) collide_pair(&v[i], &v[j]);
    for (int i = 0; i < n; i++) {
        Vehicle *c = &v[i];
        int prev = c->path_idx;
        c->lat = path_track(t, &c->path_idx, c->px, c->pz, &c->path_frac);
        walls(c, t, g, h);
        /* laps: loop tracks wrap at the end of the centre line, point-to-point tracks restart at the start */
        int np = t->npath;
        if (c->dir < 0) {
            /* oncoming traffic: from the start of the centre line back to its end */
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
        int bad = !(c->px == c->px) || !(c->py == c->py) || !(c->pz == c->pz) || !(c->yaw == c->yaw) ||
                  !(c->vx == c->vx) || !(c->vz == c->vz) || !(c->w[0] == c->w[0]) || !(c->w[2] == c->w[2]);
        if (bad || c->py < gh - 15.0f || fabsf(c->lat) > 40.0f) {
            if (bad) c->path_idx = c->path_idx > 0 && c->path_idx < np - 1 ? c->path_idx : 4;
            vehicle_place(c, t, g, c->path_idx, 0);
        }
    }
}

void vehicle_matrices(const Vehicle *v, float *b, float wheel[4][16]) {
    float sy = sinf(v->yaw), cy = cosf(v->yaw);
    float sp = sinf(v->pitch), cp = cosf(v->pitch), sr = sinf(v->roll), cr = cosf(v->roll);
    float f0[3] = {sy, 0, cy}, l0[3] = {cy, 0, -sy};
    float f[3], u1[3], l[3], u[3];
    for (int a = 0; a < 3; a++) {
        float up = a == 1 ? 1.0f : 0.0f;
        f[a] = f0[a] * cp + up * sp;
        u1[a] = up * cp - f0[a] * sp;
    }
    for (int a = 0; a < 3; a++) {
        l[a] = l0[a] * cr + u1[a] * sr;
        u[a] = u1[a] * cr - l0[a] * sr;
    }
    b[0] = l[0]; b[1] = l[1]; b[2] = l[2]; b[3] = 0;
    b[4] = u[0]; b[5] = u[1]; b[6] = u[2]; b[7] = 0;
    b[8] = f[0]; b[9] = f[1]; b[10] = f[2]; b[11] = 0;
    b[12] = v->px; b[13] = v->py; b[14] = v->pz; b[15] = 1;
    for (int i = 0; i < 4; i++) {
        const WheelGeo *w = &v->wg[i];
        float delta = i < 2 ? v->steer : 0;
        float sd = sinf(delta), cd = cosf(delta), ss = sinf(v->spin[i]), cs = cosf(v->spin[i]);
        /* R = Ry(delta) * Rx(spin) (columns) */
        float R[9] = {cd, 0, -sd,  sd * ss, cs, cd * ss,  sd * cs, -ss, cd * cs};
        float drop = v->comp[i];
        if (drop > 0.10f) drop = 0.10f;
        if (drop < -0.12f) drop = -0.12f;
        float cpos[3] = {w->x, w->hub_y, w->z};
        float tl[3];
        for (int a = 0; a < 3; a++) tl[a] = cpos[a] - (R[a] * cpos[0] + R[3 + a] * cpos[1] + R[6 + a] * cpos[2]);
        tl[1] += drop;
        /* wheel = body * [R | tl] */
        float *o = wheel[i];
        for (int col = 0; col < 3; col++)
            for (int a = 0; a < 3; a++)
                o[col * 4 + a] = b[a] * R[col * 3] + b[4 + a] * R[col * 3 + 1] + b[8 + a] * R[col * 3 + 2];
        o[3] = o[7] = o[11] = 0;
        for (int a = 0; a < 3; a++) o[12 + a] = b[12 + a] + b[a] * tl[0] + b[4 + a] * tl[1] + b[8 + a] * tl[2];
        o[15] = 1;
    }
}
