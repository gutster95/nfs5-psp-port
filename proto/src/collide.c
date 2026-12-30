/* World collision from the track geometry, ground height queries for the wheels, centre-line tracking and the
 * per-slice speed limits used by the AI.
 *
 * The game has no separate collision mesh: road (RD parts), terrain, cliffs, walls, kerbs and buildings are the
 * visible geometry. Within CORRIDOR metres of the centre line every opaque triangle is classified once at load:
 *   road groups (flag 1)           -> ground, surface 0 (road)
 *   |normal y| > GROUND_NY (60 deg)-> ground, surface 1 (off-road: less grip, more rolling drag)
 *   |normal y| < WALL_NY, tall     -> wall: the triangle's xz edges as 2D segments with its height range
 * Blended groups (glass) and vegetation textures (trees, bushes: flagged by tools/convert.py, the game has no
 * collision for plants) are skipped; cut-out textures (guardrails, fences, tree walls: ~30 % transparent) count
 * as walls only. Ground triangles and wall
 * segments share one uniform xz grid. tools/collision_map.py draws the same classification. */
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <malloc.h>
#include "game.h"
#include "load.h"

#define MAX_CELLS 120000
#define CORRIDOR 30.0f
#define GROUND_NY 0.50f   /* up to 60 deg: ground (steep ground loses grip in physics.c) */
#define WALL_NY 0.50f     /* steeper: wall (no gap: slopes in between were ignored and cars sank into hills) */
#define WALL_MIN_H 0.25f
#define OFFROAD_BIT 0x80000000u
#define GRAV 9.81f

static void path_dir(const Track *t, int i, float *dx, float *dz) {
    int n = t->npath;
    int a = i > 0 ? i - 1 : 0, b = i + 1 < n ? i + 1 : n - 1;
    float x = t->path[b].x - t->path[a].x, z = t->path[b].z - t->path[a].z;
    float l = sqrtf(x * x + z * z);
    if (l < 1e-4f) { *dx = 0; *dz = 1; return; }
    *dx = x / l; *dz = z / l;
}

static int tri_class(const Track *t, const Group *gr, const Vert *v) {
    if (gr->flags & 1) return 1;
    /* cut-out textures (guardrails, fences, tree walls) stay solid as walls but are not ground; blended
       (glass, smoke) is skipped */
    int cutout = 0;
    if (gr->tex >= 0 && gr->tex < t->ntex) {
        if (t->tex[gr->tex]->flags & (TEX_BLEND | TEX_VEGETATION)) return 0;   /* glass; plants: no collision */
        cutout = t->tex[gr->tex]->flags & TEX_CUTOUT;
    }
    float e1x = v[1].x - v[0].x, e1y = v[1].y - v[0].y, e1z = v[1].z - v[0].z;
    float e2x = v[2].x - v[0].x, e2y = v[2].y - v[0].y, e2z = v[2].z - v[0].z;
    float nx = e1y * e2z - e1z * e2y, ny = e1z * e2x - e1x * e2z, nz = e1x * e2y - e1y * e2x;
    float l2 = nx * nx + ny * ny + nz * nz;
    if (l2 < 1e-10f) return 0;
    float ny2 = ny * ny;
    if (ny2 > GROUND_NY * GROUND_NY * l2) return cutout ? 0 : 2;
    if (ny2 < WALL_NY * WALL_NY * l2) {
        float y0 = fminf(v[0].y, fminf(v[1].y, v[2].y)), y1 = fmaxf(v[0].y, fmaxf(v[1].y, v[2].y));
        if (y1 - y0 > WALL_MIN_H) return 3;
    }
    return 0;
}

/* wall triangle -> its xz edges (longer than 0.3 m) as segments with the triangle's height range. All three edges:
   a steep but not vertical rock face has a footprint of several metres, its longest edge alone let cars in. */
static int tri_segments(const Vert *v, WallSeg *w) {
    float y0 = fminf(v[0].y, fminf(v[1].y, v[2].y)), y1 = fmaxf(v[0].y, fmaxf(v[1].y, v[2].y));
    int n = 0;
    for (int i = 0; i < 3; i++) {
        int j = (i + 1) % 3;
        float dx = v[j].x - v[i].x, dz = v[j].z - v[i].z;
        if (dx * dx + dz * dz < 0.3f * 0.3f) continue;
        w[n].x0 = v[i].x; w[n].z0 = v[i].z; w[n].x1 = v[j].x; w[n].z1 = v[j].z;
        w[n].y0 = y0; w[n].y1 = y1;
        n++;
    }
    return n;
}

static inline int cell_of(const RoadGrid *g, float x, float z, int *cx, int *cz) {
    *cx = (int)((x - g->x0) * g->inv_cell);
    *cz = (int)((z - g->z0) * g->inv_cell);
    return *cx >= 0 && *cz >= 0 && *cx < g->nx && *cz < g->nz;
}

int road_build(RoadGrid *g, const Track *t) {
    memset(g, 0, sizeof(*g));
    g->verts = t->verts;
    if (t->npath < 2) return -1;
    /* grid bounds: the centre line plus the corridor */
    float x0 = 1e30f, x1 = -1e30f, z0 = 1e30f, z1 = -1e30f;
    for (int i = 0; i < t->npath; i++) {
        x0 = fminf(x0, t->path[i].x); x1 = fmaxf(x1, t->path[i].x);
        z0 = fminf(z0, t->path[i].z); z1 = fmaxf(z1, t->path[i].z);
    }
    x0 -= CORRIDOR + 8; z0 -= CORRIDOR + 8; x1 += CORRIDOR + 8; z1 += CORRIDOR + 8;
    float cell = 8.0f;
    int nx, nz;
    for (;;) {
        nx = (int)((x1 - x0) / cell) + 1;
        nz = (int)((z1 - z0) / cell) + 1;
        if (nx * nz <= MAX_CELLS) break;
        cell *= 1.25f;
    }
    g->x0 = x0; g->z0 = z0; g->inv_cell = 1.0f / cell; g->nx = nx; g->nz = nz;
    int ncell = nx * nz;
    /* corridor mask: cells within CORRIDOR of a centre-line point (slices are ~6 m apart) */
    uint8_t *mask = calloc(ncell, 1);
    g->cell_start = calloc(ncell + 1, 4);
    g->wall_start = calloc(ncell + 1, 4);
    if (!mask || !g->cell_start || !g->wall_start) { free(mask); return LOAD_NOMEM; }
    int rc = (int)(CORRIDOR * g->inv_cell) + 1;
    for (int i = 0; i < t->npath; i++) {
        int cx, cz;
        cell_of(g, t->path[i].x, t->path[i].z, &cx, &cz);
        for (int dz = -rc; dz <= rc; dz++)
            for (int dx = -rc; dx <= rc; dx++) {
                int x = cx + dx, z = cz + dz;
                if (x < 0 || z < 0 || x >= nx || z >= nz) continue;
                float ex = (fabsf((float)dx) - 1) * cell, ez = (fabsf((float)dz) - 1) * cell;
                if (ex > 0 && ez > 0 && ex * ex + ez * ez > CORRIDOR * CORRIDOR) continue;
                mask[z * nx + x] = 1;
            }
    }
    /* pass 1: count, pass 2: fill (a triangle/segment goes into every cell its xz bounding box touches) */
    int ntris = 0, nground = 0, nwalls = 0;
    for (int pass = 0; pass < 2; pass++) {
        int nw = 0;
        for (int i = 0; i < t->ngroups; i++) {
            const Group *gr = &t->groups[i];
            for (uint32_t k = 0; k + 2 < gr->count; k += 3) {
                const Vert *v = &t->verts[gr->first + k];
                int cls = tri_class(t, gr, v);
                if (!cls) continue;
                float cxm = (v[0].x + v[1].x + v[2].x) * (1.0f / 3), czm = (v[0].z + v[1].z + v[2].z) * (1.0f / 3);
                int mx, mz;
                if (cls != 1 && (!cell_of(g, cxm, czm, &mx, &mz) || !mask[mz * nx + mx])) continue;
                WallSeg ws[3];
                int nseg = cls == 3 ? tri_segments(v, ws) : 1;
                if (!nseg) continue;
                float ax = fminf(v[0].x, fminf(v[1].x, v[2].x)), bx = fmaxf(v[0].x, fmaxf(v[1].x, v[2].x));
                float az = fminf(v[0].z, fminf(v[1].z, v[2].z)), bz = fmaxf(v[0].z, fmaxf(v[1].z, v[2].z));
                int cx0 = (int)((ax - x0) * g->inv_cell), cx1 = (int)((bx - x0) * g->inv_cell);
                int cz0 = (int)((az - z0) * g->inv_cell), cz1 = (int)((bz - z0) * g->inv_cell);
                if (cx0 < 0) cx0 = 0;
                if (cz0 < 0) cz0 = 0;
                if (cx1 >= nx) cx1 = nx - 1;
                if (cz1 >= nz) cz1 = nz - 1;
                if (cls != 3) {
                    if (pass == 0) { ntris++; nground += cls == 2; }
                    for (int cz = cz0; cz <= cz1; cz++)
                        for (int cx = cx0; cx <= cx1; cx++) {
                            int c = cz * nx + cx;
                            if (pass == 0) g->cell_start[c + 1]++;
                            else g->tri_idx[g->cell_start[c]++] = (gr->first + k) / 3 | (cls == 2 ? OFFROAD_BIT : 0);
                        }
                    continue;
                }
                for (int e = 0; e < nseg; e++) {
                    const WallSeg *w = &ws[e];
                    int sx0 = (int)((fminf(w->x0, w->x1) - x0) * g->inv_cell), sx1 = (int)((fmaxf(w->x0, w->x1) - x0) * g->inv_cell);
                    int sz0 = (int)((fminf(w->z0, w->z1) - z0) * g->inv_cell), sz1 = (int)((fmaxf(w->z0, w->z1) - z0) * g->inv_cell);
                    if (sx0 < 0) sx0 = 0;
                    if (sz0 < 0) sz0 = 0;
                    if (sx1 >= nx) sx1 = nx - 1;
                    if (sz1 >= nz) sz1 = nz - 1;
                    if (pass == 0) nwalls++;
                    else g->walls[nw] = *w;
                    for (int cz = sz0; cz <= sz1; cz++)
                        for (int cx = sx0; cx <= sx1; cx++) {
                            int c = cz * nx + cx;
                            if (pass == 0) g->wall_start[c + 1]++;
                            else g->wall_idx[g->wall_start[c]++] = nw;
                        }
                    if (pass == 1) nw++;
                }
            }
        }
        if (pass == 0) {
            for (int c = 0; c < ncell; c++) {
                g->cell_start[c + 1] += g->cell_start[c];
                g->wall_start[c + 1] += g->wall_start[c];
            }
            g->tri_idx = malloc(g->cell_start[ncell] * 4 + 4);
            g->wall_idx = malloc(g->wall_start[ncell] * 4 + 4);
            g->walls = malloc(nwalls * sizeof(WallSeg) + 4);
            if (!g->tri_idx || !g->wall_idx || !g->walls) { free(mask); return LOAD_NOMEM; }
        } else {
            /* cell_start[c] now holds the end of cell c = start of c + 1: shift back */
            for (int c = ncell; c > 0; c--) {
                g->cell_start[c] = g->cell_start[c - 1];
                g->wall_start[c] = g->wall_start[c - 1];
            }
            g->cell_start[0] = 0;
            g->wall_start[0] = 0;
        }
    }
    free(mask);
    g->ntris = ntris;
    g->nground = nground;
    g->nwalls = nwalls;
    if (!ntris) return -1;
    g->bytes = (ncell + 1) * 8 + g->cell_start[ncell] * 4 + g->wall_start[ncell] * 4 + nwalls * sizeof(WallSeg);

    /* centre line: slice lengths, loop detection, curvature speed limits (mu = 1, scaled by the AI) */
    int n = t->npath;
    g->slice_len = malloc(n * 4);
    g->slice_vmax = malloc(n * 4);
    if (!g->slice_len || !g->slice_vmax) return LOAD_NOMEM;
    for (int i = 0; i < n; i++) {
        int j = i + 1 < n ? i + 1 : i;
        float dx = t->path[j].x - t->path[i].x, dz = t->path[j].z - t->path[i].z;
        g->slice_len[i] = sqrtf(dx * dx + dz * dz);
        if (g->slice_len[i] < 0.5f) g->slice_len[i] = 6.0f;
    }
    float ex = t->path[n - 1].x - t->path[0].x, ez = t->path[n - 1].z - t->path[0].z;
    g->loop = n > 10 && ex * ex + ez * ez < 30.0f * 30.0f;
    for (int i = 0; i < n; i++) {
        int a = i - 3, b = i + 3;
        if (g->loop) { a = (a + n) % n; b = b % n; }
        else { if (a < 0) a = 0; if (b > n - 1) b = n - 1; }
        float ax, az, bx, bz;
        path_dir(t, a, &ax, &az);
        path_dir(t, b, &bx, &bz);
        float cr = ax * bz - az * bx, dt = ax * bx + az * bz;
        float ang = fabsf(atan2f(cr, dt));
        float dist = 36.0f;
        float v = 100.0f;
        if (ang > 1e-3f) {
            float r = dist / (ang > 1e-3f ? ang : 1e-3f);   /* the PSP FPU traps on x/0: keep the divisor safe */
            v = sqrtf(GRAV * r);
            if (v > 100.0f) v = 100.0f;
        }
        g->slice_vmax[i] = v;
    }
    return 0;
}

void road_free(RoadGrid *g) {
    free(g->cell_start);
    free(g->tri_idx);
    free(g->wall_start);
    free(g->wall_idx);
    free(g->walls);
    free(g->slice_len);
    free(g->slice_vmax);
    memset(g, 0, sizeof(*g));
}

int g_ground_top;   /* road_ground: 1 = the highest surface wins (drawn ground: car shadows, skid marks) */

int road_ground(const RoadGrid *g, float x, float y_probe, float z, float *h, float *n, int *surf) {
    if (!g->cell_start) return 0;
    int cx, cz;
    if (!cell_of(g, x, z, &cx, &cz)) return 0;
    int c = cz * g->nx + cx;
    float best = -1e30f, best_road = -1e30f;
    const Vert *bv = 0, *rv = 0;
    for (uint32_t k = g->cell_start[c]; k < g->cell_start[c + 1]; k++) {
        uint32_t ti = g->tri_idx[k];
        const Vert *v = &g->verts[(ti & ~OFFROAD_BIT) * 3];
        /* barycentric in xz */
        float e1x = v[1].x - v[0].x, e1z = v[1].z - v[0].z, e2x = v[2].x - v[0].x, e2z = v[2].z - v[0].z;
        float den = e1x * e2z - e2x * e1z;
        if (fabsf(den) < 1e-6f) continue;
        float px = x - v[0].x, pz = z - v[0].z;
        float u = (px * e2z - e2x * pz) / den, w = (e1x * pz - px * e1z) / den;
        if (u < -1e-4f || w < -1e-4f || u + w > 1.0001f) continue;
        float y = v[0].y + u * (v[1].y - v[0].y) + w * (v[2].y - v[0].y);
        if (y > y_probe + 1.5f) continue;
        if (y > best) { best = y; bv = v; }
        if (!(ti & OFFROAD_BIT) && y > best_road) { best_road = y; rv = v; }
    }
    if (!bv) return 0;
    /* terrain often overlaps the road edge a few cm above it: the road wins when it is that close */
    int road = rv && best_road > best - (g_ground_top ? 0.0f : 0.3f);
    const Vert *v = road ? rv : bv;
    *h = road ? best_road : best;
    if (surf) *surf = !road;
    float e1x = v[1].x - v[0].x, e1y = v[1].y - v[0].y, e1z = v[1].z - v[0].z;
    float e2x = v[2].x - v[0].x, e2y = v[2].y - v[0].y, e2z = v[2].z - v[0].z;
    float nx = e1y * e2z - e1z * e2y, ny = e1z * e2x - e1x * e2z, nz = e1x * e2y - e1y * e2x;
    if (ny < 0) { nx = -nx; ny = -ny; nz = -nz; }
    float l = sqrtf(nx * nx + ny * ny + nz * nz);
    if (l < 1e-9f) { n[0] = 0; n[1] = 1; n[2] = 0; return 1; }
    n[0] = nx / l; n[1] = ny / l; n[2] = nz / l;
    return 1;
}

int road_wall(const RoadGrid *g, float x, float z, float r, float ylo, float yhi, float *onx, float *onz,
              float *open) {
    if (!g->wall_start) return 0;
    int cx0, cz0, cx1, cz1;
    cell_of(g, x - r, z - r, &cx0, &cz0);
    cell_of(g, x + r, z + r, &cx1, &cz1);
    if (cx0 < 0) cx0 = 0;
    if (cz0 < 0) cz0 = 0;
    if (cx1 >= g->nx) cx1 = g->nx - 1;
    if (cz1 >= g->nz) cz1 = g->nz - 1;
    float best = 0;
    int found = 0;
    for (int cz = cz0; cz <= cz1; cz++)
        for (int cx = cx0; cx <= cx1; cx++) {
            int c = cz * g->nx + cx;
            for (uint32_t k = g->wall_start[c]; k < g->wall_start[c + 1]; k++) {
                const WallSeg *w = &g->walls[g->wall_idx[k]];
                if (w->y1 < ylo || w->y0 > yhi) continue;
                float sx = w->x1 - w->x0, sz = w->z1 - w->z0;
                float l2 = sx * sx + sz * sz;
                float f = ((x - w->x0) * sx + (z - w->z0) * sz) / l2;
                if (f < 0) f = 0;
                if (f > 1) f = 1;
                float dx = x - (w->x0 + sx * f), dz = z - (w->z0 + sz * f);
                float d2 = dx * dx + dz * dz;
                if (d2 >= r * r) continue;
                float d = sqrtf(d2);
                float pen = r - d;
                if (pen <= best) continue;
                float nx, nz;
                if (d > 1e-4f) { nx = dx / d; nz = dz / d; }
                else { float l = sqrtf(l2); nx = -sz / l; nz = sx / l; }
                best = pen;
                *onx = nx; *onz = nz;
                found = 1;
            }
        }
    if (found) *open = best;
    return found;
}

float road_ray(const RoadGrid *g, const float *a, const float *b) {
    if (!g->wall_start) return 1.0f;
    float ylo = fminf(a[1], b[1]), yhi = fmaxf(a[1], b[1]);
    int cx0, cz0, cx1, cz1;
    cell_of(g, fminf(a[0], b[0]), fminf(a[2], b[2]), &cx0, &cz0);
    cell_of(g, fmaxf(a[0], b[0]), fmaxf(a[2], b[2]), &cx1, &cz1);
    if (cx0 < 0) cx0 = 0;
    if (cz0 < 0) cz0 = 0;
    if (cx1 >= g->nx) cx1 = g->nx - 1;
    if (cz1 >= g->nz) cz1 = g->nz - 1;
    float rx = b[0] - a[0], rz = b[2] - a[2], best = 1.0f;
    for (int cz = cz0; cz <= cz1; cz++)
        for (int cx = cx0; cx <= cx1; cx++) {
            int c = cz * g->nx + cx;
            for (uint32_t k = g->wall_start[c]; k < g->wall_start[c + 1]; k++) {
                const WallSeg *w = &g->walls[g->wall_idx[k]];
                if (w->y1 < ylo || w->y0 > yhi) continue;
                float sx = w->x1 - w->x0, sz = w->z1 - w->z0;
                float den = rx * sz - rz * sx;
                if (fabsf(den) < 1e-6f) continue;
                float qx = w->x0 - a[0], qz = w->z0 - a[2];
                float t = (qx * sz - qz * sx) / den, u = (qx * rz - qz * rx) / den;
                if (t >= 0 && t < best && u >= 0 && u <= 1) best = t;
            }
        }
    return best;
}

float path_track(const Track *t, int *idx, float x, float z, float *frac) {
    int n = t->npath, i = *idx;
    if (i < 0) i = 0;
    if (i > n - 2) i = n - 2;
    float f = 0, sx = 0, sz = 1, ax = 0, az = 0;
    for (int it = 0; it < 64; it++) {
        const PathPt *a = &t->path[i], *b = &t->path[i + 1];
        sx = b->x - a->x; sz = b->z - a->z;
        float l2 = sx * sx + sz * sz;
        if (l2 < 1e-4f) l2 = 1e-4f;
        ax = a->x; az = a->z;
        f = ((x - ax) * sx + (z - az) * sz) / l2;
        if (f > 1.0f && i < n - 2) { i++; continue; }
        if (f < 0.0f && i > 0) { i--; continue; }
        break;
    }
    *idx = i;
    if (frac) *frac = f < 0 ? 0 : f > 1 ? 1 : f;
    float l = sqrtf(sx * sx + sz * sz);
    if (l < 1e-3f) return 0;
    /* left = up x forward = (fz, -fx) */
    return ((x - ax) * sz - (z - az) * sx) / l;
}
