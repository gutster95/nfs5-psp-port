#ifndef ME_H
#define ME_H
#include <stdint.h>
#include "engine.h"

int me_start(void);        /* 1 = running on the Media Engine, <= 0 = not available (stay on the main CPU) */
int me_active(void);
void me_post(const SceneIn *in, uint32_t *list, int list_words, Vert *vbuf, int vbuf_verts);
/* 0 = done; -1 = the ME did not finish within 300 ms: it is marked dead (me_active() = 0) */
int me_wait(SceneStats *st);
uint32_t me_seq(void);
uint32_t me_done(void);
uint32_t me_alive(void);
float me_wait_ms(void);     /* how long the main CPU waited for the ME after the GE was done */

#endif
