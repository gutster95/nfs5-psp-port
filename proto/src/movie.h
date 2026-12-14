/* EA MAD movies (FEData/Movies/<name>.mad, copied unchanged to data/movies/): intro, chronicle and era films.
   Format and reference decoder: tools/ea_mad.py. */
#ifndef MOVIE_H
#define MOVIE_H
#include <stdint.h>
#include "fe.h"

void movie_init(const char *base);                        /* data root ("ms0:/PSP/GAME/X/") */
int movie_open(const char *name, int audio, int loop);   /* data/movies/<name>.mad; 0 = ok */
void movie_close(void);
const char *movie_name(void);                             /* "" when none is open */
int movie_update(void);       /* main thread, once per shown frame: decodes due frames; 0 when finished */
const FeImg *movie_frame(void);                           /* the current picture (ABGR 8888) or 0 */
void movie_draw(int x, int y, int w, int h);
void movie_draw_wide(void);
void movie_draw_oval(int x, int y, int w, int h, uint32_t col);         /* in the ellipse of the rectangle (MOVIECIRCLE) */                               /* full screen without the film's letterbox bars */              /* picture letterboxed into the rectangle */
void movie_mix(int32_t *acc, int n, int out_rate);        /* audio thread: adds the film's sound */
void movie_debug(char *o, int n);
void movie_stats(int *frames, int *late, int *decode_us);

#endif
