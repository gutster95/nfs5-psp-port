/* Rain and snow of the race (port of the original's weather manager [0x627e08]). */
#ifndef WEATHER_H
#define WEATHER_H
#include <stdint.h>

int weather_load(const char *path);   /* tracks/<t>.wx; returns the key count (0: no weather) */
void weather_free(void);
/* intensities at original track node `node` of `nnodes` (SkyManager readers 0x45a8e0 / 0x45a940) */
void weather_at(int node, int nnodes, float *rain, float *snow);
/* move the particles by dt seconds for the camera (view = world view matrix, column major) and write the triangles
   of frame buffer slot b (world coordinates minus org); colour = vertex colour (night dims it) */
void weather_frame(int b, float dt, const float view[16], const float eye[3], const float org[3], int node,
                   int nnodes, uint32_t colour);
/* draw slot b into the current sceGu list (view = the rebased view matrix); returns the triangle count */
int weather_draw(int b, const float view_rebased[16]);
float weather_flash(void);
int weather_flashes(void);
int weather_thunder(float *pan);
int weather_thunders(void);           /* thunders played (log) */      /* thunder sample 0..8 due now (once), else -1 */
float weather_fog(uint32_t *abgr);    /* world fog at the last node: density per metre (0 none) and colour */            /* flashes started so far (log) */            /* lightning: frame brightening 0..1 now */
int weather_particles(void);          /* live particles (both systems), for the log */

#endif
