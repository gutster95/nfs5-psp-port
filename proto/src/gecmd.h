/* Raw GE command emission (no libpspgu, no syscalls): usable on the main CPU and on the Media Engine.
 * Encodings as used by pspsdk's libpspgu (checked against its disassembly). */
#ifndef GECMD_H
#define GECMD_H
#include <stdint.h>

#define GE(cmd, arg) ((((uint32_t)(cmd)) << 24) | (((uint32_t)(arg)) & 0xFFFFFFu))

enum {
    GE_VADDR = 0x01, GE_PRIM = 0x04, GE_CALL = 0x0A, GE_RET = 0x0B, GE_BASE = 0x10, GE_VTYPE = 0x12,
    GE_CULLE = 0x1D, GE_TME = 0x1E, GE_FGE = 0x1F, GE_ABE = 0x21, GE_ATE = 0x22, GE_ZTE = 0x23,
    GE_WORLDN = 0x3A, GE_WORLDD = 0x3B, GE_VIEWN = 0x3C, GE_VIEWD = 0x3D,
    GE_TBP0 = 0xA0, GE_TBW0 = 0xA8, GE_CBP = 0xB0, GE_CBPH = 0xB1, GE_TSIZE0 = 0xB8,
    GE_TMODE = 0xC2, GE_TPSM = 0xC3, GE_CLOAD = 0xC4, GE_CMODE = 0xC5, GE_TFUNC = 0xC9, GE_TFLUSH = 0xCB,
    GE_ATST = 0xDB, GE_BLEND = 0xDF, GE_ZMSK = 0xE7,
};

/* vertex type: float uv, 8888 colour, float xyz, transformed by the GE */
#define VT_TCV 0x19Fu   /* GU_TEXTURE_32BITF | GU_COLOR_8888 | GU_VERTEX_32BITF */

typedef struct { uint32_t *p, *end; } GeList;

static inline void ge_put(GeList *l, uint32_t w) { if (l->p < l->end) *l->p++ = w; }

static inline uint32_t ge_f24(float f) { union { float f; uint32_t u; } c = {f}; return c.u >> 8; }

static inline void ge_draw(GeList *l, int prim, const void *verts, int count) {
    uint32_t a = (uint32_t)verts;
    ge_put(l, GE(GE_BASE, (a >> 8) & 0xF0000));
    ge_put(l, GE(GE_VADDR, a));
    ge_put(l, GE(GE_PRIM, ((uint32_t)prim << 16) | (uint32_t)count));
}

static inline int ge_log2(int v) { int r = 0; while ((1 << r) < v) r++; return r; }

/* 8-bit swizzled texture with its 256-entry 8888 palette; mips: number of smaller levels stored after the base
   image (w/2 x h/2 ...), the GE picks the level by itself (TLEVEL auto) */
static inline void ge_texture(GeList *l, const void *pixels, int w, int h, const void *clut, int nmip) {
    uint32_t c = (uint32_t)clut, t = (uint32_t)pixels;
    ge_put(l, GE(GE_TMODE, ((uint32_t)nmip << 16) | 1));
    uint32_t lt = t + (uint32_t)(w * h);
    for (int k = 1; k <= nmip; k++) {
        int lw = w >> k, lh = h >> k;
        ge_put(l, GE(GE_TBP0 + k, lt));
        ge_put(l, GE(GE_TBW0 + k, ((lt >> 8) & 0xF0000) | (uint32_t)lw));
        ge_put(l, GE(GE_TSIZE0 + k, (ge_log2(lh) << 8) | ge_log2(lw)));
        lt += (uint32_t)(lw * lh);
    }
    ge_put(l, GE(GE_CBP, c));
    ge_put(l, GE(GE_CBPH, (c >> 8) & 0xF0000));
    ge_put(l, GE(GE_CLOAD, 32));
    ge_put(l, GE(GE_TBP0, t));
    ge_put(l, GE(GE_TBW0, ((t >> 8) & 0xF0000) | (uint32_t)w));
    ge_put(l, GE(GE_TSIZE0, (ge_log2(h) << 8) | ge_log2(w)));
    ge_put(l, GE(GE_TFLUSH, 0));
}

/* column-major 4x4 (like ScePspFMatrix4); the GE takes the 4x3 part */
static inline void ge_matrix43(GeList *l, int sel, int data, const float *m) {
    ge_put(l, GE(sel, 0));
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 3; j++) ge_put(l, GE(data, ge_f24(m[i * 4 + j])));
}

#endif
