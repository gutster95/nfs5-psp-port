/* Damage: the game's damaged vertices are per-vertex displacements of the fully dented car (.car v3). Impacts
 * from the physics (velocity change per zone) raise the damage of four zones; the deformed vertices of the two
 * near LODs are rebuilt for this car only when its damage changes, spread over frames by a vertex budget. */
#include <stdlib.h>
#include <string.h>
#include <malloc.h>
#include "game.h"

#define DV_MIN 2.5f          /* m/s: smaller knocks leave no mark */
#define DV_FULL 25.0f        /* m/s above DV_MIN for a fully dented zone */

void damage_hit(CarDamage *d, float hit[4]) {
    for (int z = 0; z < 4; z++) {
        if (hit[z] > DV_MIN) {
            d->zone[z] += (hit[z] - DV_MIN) / DV_FULL;
            if (d->zone[z] > 1) d->zone[z] = 1;
            d->dirty = 2;
        }
        hit[z] = 0;
    }
}

static inline float clamp01(float x) { return x < 0 ? 0 : x > 1 ? 1 : x; }

/* Works through at most `budget` vertices from the car's cursor (a pass restarts when a new hit arrives).
   The buffer is shown (damage_verts) only after its first complete pass. Returns the vertices processed;
   *done is set to 1 when a pass finished. */
int damage_update(CarDamage *d, const CarModel *m, int budget, int *done) {
    if (!d->dirty || !m->dmg || !m->ndeform || budget <= 0) return 0;
    if (!d->buf) {
        d->buf = memalign(64, m->ndeform * sizeof(Vert));
        if (!d->buf) { d->dirty = 0; return 0; }
    }
    if (d->dirty == 2) { d->cursor = 0; d->dirty = 1; }   /* new hit: restart the pass with the new zones */
    const float zf = d->zone[0], zr = d->zone[1], zl = d->zone[2], zrt = d->zone[3];
    const Vert *src = m->verts;
    Vert *dst = d->buf;
    uint32_t i = d->cursor, e = i + (uint32_t)budget;
    if (e > m->ndeform) e = m->ndeform;
    const int8_t *dm = m->dmg + 4 * i;
    for (; i < e; i++, dm += 4) {
        dst[i] = src[i];
        if (!(dm[0] | dm[1] | dm[2])) continue;
        float x = src[i].x, z = src[i].z;
        /* model space: front +z, left +x */
        float w = zf * clamp01((z + 0.3f) * (1.0f / 1.9f)) + zr * clamp01((0.3f - z) * (1.0f / 1.9f)) +
                  zl * clamp01(x * (1.0f / 0.8f)) + zrt * clamp01(-x * (1.0f / 0.8f));
        if (w > 1) w = 1;
        w *= 1.0f / 256.0f;
        dst[i].x = x + dm[0] * w;
        dst[i].y = src[i].y + dm[1] * w;
        dst[i].z = z + dm[2] * w;
    }
    int n = (int)(i - d->cursor);
    d->cursor = i;
    if (i >= m->ndeform) {
        d->cursor = 0;
        d->dirty = 0;
        d->ready = 1;
        *done = 1;
    }
    return n;
}

void damage_free(CarDamage *d) {
    free(d->buf);
    memset(d, 0, sizeof(*d));
}
