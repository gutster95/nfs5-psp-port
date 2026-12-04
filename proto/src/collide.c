/* Road collision: a uniform xz grid over the road triangles (track groups flagged as road), ground height
 * queries for the wheels, centre-line tracking and the per-slice speed limits used by the AI. */
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <malloc.h>
#include "game.h"

#define MAX_CELLS 120000
#define GRAV 9.81f

static void path_dir(const Track *t, int i, float *dx, float *dz) {
    int n = t->npath;
    int a = i > 0 ? i - 1 : 0, b = i + 1 < n ? i + 1 : n - 1;
    float x = t->path[b].x - t->path[a].x, z = t->path[b].z - t->path[a].z;
    float l = sqrtf(x * x + z * z);
    if (l < 1e-4f) { *dx = 0; *dz = 1; return; }
    *dx = x / l; *dz = z / l;
}

int road_build(RoadGrid *g, const Track *t) {
    memset(g, 0, sizeof(*g));
    g->verts = t->verts;
    float x0 = 1e30f, x1 = -1e30f, z0 = 1e30f, z1 = -1e30f;
    int ntris = 0;
    for (int i = 0; i < t->ngroups; i++) {
        const Group *gr = &t->groups[i];
        if (!(gr->flags & 1)) continue;
        for (uint32_t k = 0; k < gr->count; k++) {
            const Vert *v = &t->verts[gr->first + k];
            if (v->x < x0) x0 = v->x;
            if (v->x > x1) x1 = v->x;
            if (v->z < z0) z0 = v->z;
            if (v->z > z1) z1 = v->z;
        }
        ntris += gr->count / 3;
    }
    g->ntris = ntris;
    if (!ntris) return -1;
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
    g->cell_start = calloc(ncell + 1, 4);
    if (!g->cell_start) return -2;
    /* pass 1: count, pass 2: fill (a triangle goes into every cell its xz bounding box touches) */
    for (int pass = 0; pass < 2; pass++) {
        for (int i = 0; i < t->ngroups; i++) {
            const Group *gr = &t->groups[i];
            if (!(gr->flags & 1)) continue;
            for (uint32_t k = 0; k + 2 < gr->count; k += 3) {
                const Vert *v = &t->verts[gr->first + k];
                float ax = fminf(v[0].x, fminf(v[1].x, v[2].x)), bx = fmaxf(v[0].x, fmaxf(v[1].x, v[2].x));
                float az = fminf(v[0].z, fminf(v[1].z, v[2].z)), bz = fmaxf(v[0].z, fmaxf(v[1].z, v[2].z));
                int cx0 = (int)((ax - x0) * g->inv_cell), cx1 = (int)((bx - x0) * g->inv_cell);
                int cz0 = (int)((az - z0) * g->inv_cell), cz1 = (int)((bz - z0) * g->inv_cell);
                for (int cz = cz0; cz <= cz1; cz++)
                    for (int cx = cx0; cx <= cx1; cx++) {
                        int c = cz * nx + cx;
                        if (pass == 0) g->cell_start[c + 1]++;
                        else g->tri_idx[g->cell_start[c]++] = (gr->first + k) / 3;
                    }
            }
        }
        if (pass == 0) {
            for (int c = 0; c < ncell; c++) g->cell_start[c + 1] += g->cell_start[c];
            g->tri_idx = malloc(g->cell_start[ncell] * 4 + 4);
            if (!g->tri_idx) return -3;
        } else {
            /* cell_start[c] now holds the end of cell c = start of c + 1: shift back */
            for (int c = ncell; c > 0; c--) g->cell_start[c] = g->cell_start[c - 1];
            g->cell_start[0] = 0;
        }
    }
    g->bytes = (ncell + 1) * 4 + g->cell_start[ncell] * 4;

    /* centre line: slice lengths, loop detection, curvature speed limits (mu = 1, scaled by the AI) */
    int n = t->npath;
    g->slice_len = malloc(n * 4);
    g->slice_vmax = malloc(n * 4);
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
    free(g->slice_len);
    free(g->slice_vmax);
    memset(g, 0, sizeof(*g));
}

int road_ground(const RoadGrid *g, float x, float y_probe, float z, float *h, float *n) {
    if (!g->cell_start) return 0;
    int cx = (int)((x - g->x0) * g->inv_cell), cz = (int)((z - g->z0) * g->inv_cell);
    if (cx < 0 || cz < 0 || cx >= g->nx || cz >= g->nz) return 0;
    int c = cz * g->nx + cx;
    float best = -1e30f;
    int found = 0;
    for (uint32_t k = g->cell_start[c]; k < g->cell_start[c + 1]; k++) {
        const Vert *v = &g->verts[g->tri_idx[k] * 3];
        /* barycentric in xz */
        float e1x = v[1].x - v[0].x, e1z = v[1].z - v[0].z, e2x = v[2].x - v[0].x, e2z = v[2].z - v[0].z;
        float den = e1x * e2z - e2x * e1z;
        if (fabsf(den) < 1e-6f) continue;
        float px = x - v[0].x, pz = z - v[0].z;
        float u = (px * e2z - e2x * pz) / den, w = (e1x * pz - px * e1z) / den;
        if (u < -1e-4f || w < -1e-4f || u + w > 1.0001f) continue;
        float y = v[0].y + u * (v[1].y - v[0].y) + w * (v[2].y - v[0].y);
        if (y > y_probe + 1.5f || y <= best) continue;
        best = y;
        found = 1;
        float e1y = v[1].y - v[0].y, e2y = v[2].y - v[0].y;
        float nx = e1y * e2z - e1z * e2y, ny = e1z * e2x - e1x * e2z, nz = e1x * e2y - e1y * e2x;
        if (ny < 0) { nx = -nx; ny = -ny; nz = -nz; }
        float l = sqrtf(nx * nx + ny * ny + nz * nz);
        n[0] = nx / l; n[1] = ny / l; n[2] = nz / l;
    }
    if (found) *h = best;
    return found;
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
