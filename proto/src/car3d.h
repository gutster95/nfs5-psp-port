#ifndef CAR3D_H
#define CAR3D_H
#include <stdint.h>
/* the turning 3D car of the front end; model = converted car name, style = body style (nfs5.car +0x1c0),
   paint = body colour (R | G << 8 | B << 16) */
void car3d_draw(const char *base, const char *model, int style, uint32_t paint, int x, int y, int w, int h,
                float angle);
void car3d_free(void);
/* full-screen front end room (garage, dealer, factory, track, victory) with the car in it; t = seconds.
   Returns 0 if the room is not available (nothing drawn). */
int car3d_room(const char *base, const char *room, const char *model, int style, uint32_t paint, const char *track,
               float t);   /* track: nfs5.trk name for the track room's pictures */
#endif
