/* Damage: the game's damaged vertices are per-vertex displacements of the fully dented car (.car v3). Impacts
 * from the physics (velocity change per zone) raise the damage of four zones; the deformed vertices of the two
 * near LODs are rebuilt for this car only when its damage changes, so the per-frame cost is zero. */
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
            d->dirty = 1;
        }
        hit[z] = 0;
    }
}

static inline float clamp01(float x) { return x < 0 ? 0 : x > 1 ? 1 : x; }

int damage_update(CarDamage *d, const CarModel *m) {
    if (!d->dirty || !m->dmg || !m->ndeform) return 0;
    d->dirty = 0;
    if (!d->buf) {
        d->buf = memalign(64, m->ndeform * sizeof(Vert));
        if (!d->buf) return 0;
        memcpy(d->buf, m->verts, m->ndeform * sizeof(Vert));
    }
    const float zf = d->zone[0], zr = d->zone[1], zl = d->zone[2], zrt = d->zone[3];
    const Vert *src = m->verts;
    const int8_t *dm = m->dmg;
    Vert *dst = d->buf;
    for (uint32_t i = 0; i < m->ndeform; i++, dm += 4) {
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
    return 1;
}

void damage_free(CarDamage *d) {
    free(d->buf);
    memset(d, 0, sizeof(*d));
}
