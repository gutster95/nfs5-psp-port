#ifndef CAR3D_H
#define CAR3D_H
#include <stdint.h>
/* the turning 3D car of the front end; model = converted car name, style = body style (nfs5.car +0x1c0),
   paint = body colour (R | G << 8 | B << 16) */
void car3d_draw(const char *base, const char *model, int style, uint32_t paint, int x, int y, int w, int h,
                float angle);
void car3d_free(void);
#endif
