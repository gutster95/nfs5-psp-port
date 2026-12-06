#ifndef COCKPIT_H
#define COCKPIT_H
#include <stdint.h>
#include "engine.h"
typedef struct {
    const CarModel *model;       /* 0: no cockpit this frame */
    const uint32_t *clut;
    const Vert *dverts;
    float m[16];                 /* the car's matrix (column major) */
    float wheel_angle;           /* steering wheel rotation, rad */
    int roof_down;               /* convertible top down */
} Cockpit;
/* after the scene: the player's car from the driver's eye; proj_scene = the scene's projection */
void cockpit_draw(const Cockpit *ck, const float *proj_scene);
#endif
