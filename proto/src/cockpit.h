#ifndef COCKPIT_H
#define COCKPIT_H
#include <stdint.h>
#include "engine.h"
typedef struct {
    const CarModel *model;       /* 0: no cockpit this frame */
    const uint32_t *clut;           /* paint palette (body, stripes, interior colour) */
    const Vert *dverts;
    float m[16];                 /* the car's matrix (column major) */
    float steer;                 /* steering input -1..1 (+ = left) */
    int roof_down;               /* convertible top down */
    uint32_t dim;                /* night/dusk: interior lit by this ambient colour (0xBBGGRR), 0 = day */
    float gauge_a[2];            /* dial angles (degrees, HUD convention) of the speedometer and tachometer needles */
    const EnvVert *denv;         /* the dented reflection stream (with dverts) */
    const TexRec *env_tex[3];    /* reflection sphere maps SPC1..3 (0: no glass reflections) */
    float cam_right[3], cam_up[3];   /* camera axes in world space (environment map basis) */
    const TexRec *decal;         /* race number texture or 0 */
} Cockpit;
/* after the scene: the player's car from the driver's eye; proj_scene = the scene's projection */
void cockpit_draw(const Cockpit *ck, const float *proj_scene);
#endif
