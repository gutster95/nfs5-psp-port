/* NFS5 PSP engine skeleton: shared types. */
#ifndef ENGINE_H
#define ENGINE_H
#include <stdint.h>

#define SCR_W 480
#define SCR_H 272
#define MAX_CARS 16          /* racers + traffic */

/* ---- data files (tools/convert.py) ---- */
typedef struct { uint16_t w, h, flags, npaint; uint32_t pad[2]; uint32_t pal[256]; } TexRec;   /* + pixels */
enum { TEX_CUTOUT = 1, TEX_BLEND = 2, TEX_PAINT = 4, TEX_VEGETATION = 8 };   /* VEGETATION: tracks, no collision */
static inline const void *tex_pixels(const TexRec *t) { return (const uint8_t *)t + sizeof(TexRec); }

typedef struct { float cx, cy, cz, r; uint32_t first, count; int16_t tex; uint16_t flags; uint32_t pad; } Group;
typedef struct { float u, v; uint32_t c; float x, y, z; } Vert;   /* 24 bytes, VT_TCV */
typedef struct { float x, y, z, fx, fy, fz; } PathPt;

typedef struct {
    uint8_t *blob;
    int ntex, ngroups, nverts, npath;
    TexRec **tex;
    Group *groups;
    Vert *verts;
    PathPt *path;
    int sky_tex;
    uint32_t sky_top, sky_horizon, fog;
    char name[32];
    int size, nverts_file, ngroups_file;   /* blob size; counts before track_grow */
} Track;

typedef struct { uint32_t first, count; int16_t page; uint16_t flags; uint8_t part, pad[3]; float px, py, pz; uint32_t pad2; } Batch;
/* CUTOUT: rims (alpha test only for them); PAINT: material uses a CarExt* shader -> paint CLUT;
   WINDOW: CarWindow glass (left out in the driver's view) */
enum { BATCH_BLEND = 2, BATCH_PAINT = 4, BATCH_CUTOUT = 8, BATCH_WINDOW = 32, BATCH_ROOF_UP = 64, BATCH_ROOF_DOWN = 128,
       BATCH_DRIVER = 256, BATCH_HANDS = 512, BATCH_INTERIOR = 1024 };
/* INTERIOR: CarInt material, its grey pixels take the interior colour (CarInst.iclut) */
/* cockpit set: DRIVER = body, head, arms, legs (seen from outside, not from the driver's eye); HANDS = the detailed
   hands of the driver's view, one copy per steering frame (Batch.pad[0] = frame + 1) */
/* ROOF_UP / ROOF_DOWN: convertible top up (soft top) / down (folded top), drawn by the CarInst's roof state */

typedef struct {
    uint8_t *blob;
    int npages, nbatches;
    TexRec **pages;
    Batch *batches;
    Vert *verts;
    uint32_t lod_first[4], lod_count[4];
    int nverts;
    const int8_t *dmg;             /* v3: per vertex dx, dy, dz, pad of the fully dented car (1/256 m) or 0 */
    uint32_t ndeform;              /* vertices of LOD 0 and 1 (the ones that are deformed per instance) */
    int npaints;
    uint32_t paints[8];
    float radius;
    uint32_t int_first, int_count; /* cockpit batches (interior, driver's arms/hands; part 5 = steering wheel) */
    char name[32];
} CarModel;

/* ---- scene description handed to the scene builder (main CPU or Media Engine) ---- */
typedef struct {
    const CarModel *model;
    const uint32_t *clut;          /* paint palette for the paintable page (256 entries) or 0 */
    const uint32_t *iclut;         /* interior colour palette (BATCH_INTERIOR batches) or 0 */
    float m[16];                   /* model matrix, column major */
    float wm[4][16];               /* wheel matrices (batch part 1..4: FL FR RL RR) */
    const Vert *dverts;            /* deformed copy of the first ndeform vertices (damage) or 0 */
    int roof_down;                 /* convertible with the top down: folded top, and the cockpit is drawn (LOD 0/1) */
} CarInst;

typedef struct {
    const Track *track;
    float eye[3], view[16], kx, ky; /* view matrix (column major), projection scale x/y */
    float view_dist;
    int clip, textures, ncars;
    CarInst cars[MAX_CARS];
    /* car shadows (R3DCar_DrawShadow 0x43b820): per car a triangle list in world space (shadow_v + g.first,
       g.count vertices, bounding sphere in g), untextured, blended over the track, drawn before the cars */
    const Vert *shadow_v;
    int nshadow;
    Group shadow_g[MAX_CARS];
} SceneIn;

typedef struct {
    int tris, groups, clipped_groups, clipped_tris, car_tris, tex_binds, words;
    int overflow;
} SceneStats;

void scene_init(void);
/* builds the scene as a GE call list (ends with RET) into list, clipped/generated vertices into vbuf */
void scene_build(const SceneIn *in, uint32_t *list, int list_words, Vert *vbuf, int vbuf_verts, SceneStats *st);

/* ---- assets.c ---- */
int track_load(Track *t, const char *path);
void track_free(Track *t);
/* room for add_groups more groups and add_verts more vertices (the blob moves: call before other code keeps
   pointers into the track); returns the index of the first new vertex, -1 on failure */
int track_grow(Track *t, int add_groups, int add_verts);
int car_load(CarModel *c, const char *path);
void car_free(CarModel *c);
void car_make_clut(const CarModel *c, uint32_t paint, uint32_t *clut);
void car_make_iclut(const CarModel *c, uint32_t colour, uint32_t *clut);   /* interior colour (x2 modulation) */
/* palette for batch b: the paint / interior CLUT when the batch and its page take it, else 0 (page palette) */
static inline const uint32_t *batch_clut(const TexRec *t, unsigned flags, const uint32_t *clut, const uint32_t *iclut) {
    if (!t || !(t->flags & TEX_PAINT)) return 0;
    if (flags & BATCH_PAINT) return clut;
    if (flags & BATCH_INTERIOR) return iclut;   /* the original tints the whole trim (PC screenshot: Boxster red) */
    return 0;
}
void path_at(const Track *t, float s, float *pos, float *fwd);

/* ---- small math ---- */
void mat_identity(float *m);
void mat_lookat(float *m, const float *eye, const float *at, const float *up);
void mat_persp(float *m, float fovy_deg, float aspect, float n, float f);

#endif
