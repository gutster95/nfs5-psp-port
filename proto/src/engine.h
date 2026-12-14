/* NFS5 PSP engine skeleton: shared types. */
#ifndef ENGINE_H
#define ENGINE_H
#include <stdint.h>

#define SCR_W 480
#define SCR_H 272
#define MAX_CARS 16          /* racers + traffic */

/* ---- data files (tools/convert.py) ---- */
/* + pixels, then pad[0] mip levels (w/2 x h/2, w/4 x h/4 ...; tracks), each swizzled */
typedef struct { uint16_t w, h, flags, npaint; uint32_t pad[2]; uint32_t pal[256]; } TexRec;
enum { TEX_CUTOUT = 1, TEX_BLEND = 2, TEX_PAINT = 4, TEX_VEGETATION = 8 };   /* VEGETATION: tracks, no collision */
static inline const void *tex_pixels(const TexRec *t) { return (const uint8_t *)t + sizeof(TexRec); }
/* race effect textures of Render/common.fsh (data/fx/common.tex, main.c fx_load): car shadow, skid marks */
enum { TFX_SHAD, TFX_SKDP, TFX_CARG, TFX_SPIK, TFX_GLNT, TFX_RAIN, TFX_SNOW, TFX_SPC1, TFX_SPC2, TFX_SPC3, TFX_FE, TFX_N };   /* + Render/particle.fsh rain, snow */
const TexRec *fx_tex(int k);   /* NULL if missing */

typedef struct { float cx, cy, cz, r; uint32_t first, count; int16_t tex; uint16_t flags; uint32_t pad; } Group;
typedef struct { float u, v; uint32_t c; float x, y, z; } Vert;   /* 24 bytes, VT_TCV */
typedef struct { float x, y, z, fx, fy, fz; } PathPt;
/* car light glare (<car>.glr, tools/convert.py write_glares; R3DCar_DrawGlares 0x43d800): position and facing normal
   in the .car space, size |A|, stretch |B|, ARGB colours of the two sprite passes, kind (type table 0x5cd73c),
   light group (R3DCar_UpdateLights 0x439360), dir = only seen head-on */
typedef struct { float x, y, z, nx, ny, nz, size, stretch; uint32_t col0, col1; uint8_t kind, group, dir, pad; } Glare;

typedef struct { float x0, y0, z0, x1, y1, z1; uint32_t first, count; } TrackCell;

typedef struct {
    uint8_t *blob;
    int ntex, ngroups, nverts, npath;
    TexRec **tex;
    Group *groups;
    Vert *verts;
    PathPt *path;
    int sky_tex;
    uint32_t sky_top, sky_horizon, fog;
    int sky_dome, sky_cloud;               /* texture index of the dome map / cloud layer, -1 = none */
    uint8_t cloud_sx, cloud_sy, wind, wind_dir2;   /* cloud tiling, wind speed, direction / 2 (Sky/<track>.txt) */
    /* horizon ring (Sky/<track>.bin, SkyHorizon_Build 0x459d30): 16 flat quads, vertex i at (ring_x, ring_z)[i] (unit
       circle, render axes), edges at ring_lo / ring_hi x radius (heights at radius 400 / 400), per segment u0/u1 and
       v range in `horz`, vertex colours from hzcl (upper, lower) */
    float ring_x[17], ring_z[17], ring_lo, ring_hi;
    float ring_u0[16], ring_u1[16], ring_vt[16], ring_vb[16];
    uint32_t ring_ct[17], ring_cb[17];
    char name[32];
    int size, nverts_file, ngroups_file;   /* blob size; counts before track_grow */
    /* culling cells (track_cells): groups binned on a 64 m xz grid, per cell the bounds of its groups' spheres; the
       scene drops whole cells outside the view. Rebuilt after track_grow (mission props). */
    TrackCell *cells;
    uint32_t *cell_groups;
    int ncells;
} Track;

typedef struct { uint32_t first, count; int16_t page; uint16_t flags; uint8_t part, pad[3]; float px, py, pz; uint32_t pad2; } Batch;
/* CUTOUT: rims (alpha test only for them); PAINT: material uses a CarExt* shader -> paint CLUT;
   WINDOW: CarWindow glass (left out in the driver's view) */
enum { BATCH_BLEND = 2, BATCH_PAINT = 4, BATCH_CUTOUT = 8, BATCH_WINDOW = 32, BATCH_ROOF_UP = 64, BATCH_ROOF_DOWN = 128,
       BATCH_DRIVER = 256, BATCH_HANDS = 512, BATCH_INTERIOR = 1024, BATCH_ENV = 2048,
       BATCH_DECAL = 0x4000 };
/* DECAL: race number plate (slot 10 type 1 articles), drawn with the car instance's number texture
   (car_decal_make; UVs in its 128 x 64 space) or left out; pad2 = field width | height << 16 */
/* ENV: CarExtEnv / CarWindow batch of LOD 0/1 with a sphere-map reflection pass (R3DSpecularTextureLayer 0x445520):
   slot (flags >> 12) & 3 = carcmn.fsh SPC1..3, pad2 = first vertex in CarModel.env */
typedef struct { int8_t n[3], pad; float x, y, z; } EnvVert;   /* GU_NORMAL_8BIT | GU_VERTEX_32BITF */
/* INTERIOR: unused since 2026-12-12 (the interior colour is colour 4 of the car's paint bands) */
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
    const EnvVert *env;            /* reflection pass vertices or 0 */
    uint32_t nenv;
    const int8_t *dmg;             /* v3: per vertex dx, dy, dz, pad of the fully dented car (1/256 m) or 0 */
    uint32_t ndeform;              /* vertices of LOD 0 and 1 (the ones that are deformed per instance) */
    int npaints;
    uint32_t paints[8];
    float radius;
    uint32_t int_first, int_count; /* cockpit batches (interior, driver's arms/hands; part 5 = steering wheel) */
    uint8_t *glare_blob;
    const Glare *glares;           /* light glares (<car>.glr) or 0 */
    int nglares;
    char name[32];
} CarModel;

/* ---- scene description handed to the scene builder (main CPU or Media Engine) ---- */
typedef struct {
    const CarModel *model;
    const uint32_t *clut;          /* paint palette for the paintable page (256 entries) or 0 */
    float m[16];                   /* model matrix, column major */
    float wm[4][16];               /* wheel matrices (batch part 1..4: FL FR RL RR) */
    const Vert *dverts;            /* deformed copy of the first ndeform vertices (damage) or 0 */
    const EnvVert *denv;           /* its reflection stream (with dverts) or 0 */
    int roof_down;                 /* convertible with the top down: folded top, and the cockpit is drawn (LOD 0/1) */
    const TexRec *decal;           /* race number texture or 0 (no number: plates left out) */
} CarInst;

typedef struct {
    const Track *track;
    float eye[3], view[16], kx, ky; /* view matrix (column major, world space: culling), projection scale x/y */
    /* render origin: every matrix sent to the GE is relative to it. The GE takes matrices as 24-bit floats (16-bit
       mantissa): with world coordinates in them (km from the track origin) positions snapped in 1..3 cm steps,
       independently for the camera and each car, so cars and above all the cockpit shook on the PSP (worse the
       farther from the origin; PPSSPP computes in full float). A multiple of 32 m near the eye: exact in 24 bits. */
    float org[3];
    float view_dist;
    float time;                    /* seconds: UV animation of track groups (flag 0x20) */
    int skip;                      /* cost checks: 1 translucent track groups, 2 cars */
    int use_mips;                  /* use the track textures' mip levels */
    int mip_bias;                  /* mip level bias in 1/16 levels (negative = sharper) */
    const TexRec *env_tex[3];      /* car reflection sphere maps SPC1..3 (0: no reflection pass) */
    uint32_t night_mul;            /* night/dusk: the frame is multiplied by this colour (0xBBGGRR) before the light
                                      glares; 0 = day */
    int clip, textures, ncars;
    CarInst cars[MAX_CARS];
    /* car shadows (R3DCar_DrawShadow 0x43b820): per car a triangle list in world space (shadow_v + g.first,
       g.count vertices, bounding sphere in g), textured with SHAD (shadow_tex, alpha only), blended over the
       track without the alpha test, drawn before the cars */
    const Vert *shadow_v;
    const TexRec *shadow_tex;
    int nshadow;
    Group shadow_g[MAX_CARS];
    /* car light glares: world-space sprites (2 vertices each), pass 0 with glare_tex[0] (CARG), pass 1 with
       glare_tex[1] (SPIK); additive, depth tested without depth write, after the cars */
    /* skid marks: world-space triangles in blocks (skid_g: first/count/bounding sphere), SKDP texture, blended
       without depth write after the shadows */
    const Vert *skid_v;
    const TexRec *skid_tex;
    int nskid;
    const Group *skid_g;
    const Vert *glare_v[2];
    int nglare[2];
    const TexRec *glare_tex[2];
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
int track_cells(Track *t);   /* (re)build the culling cells; returns the cell count */
/* room for add_groups more groups and add_verts more vertices (the blob moves: call before other code keeps
   pointers into the track); returns the index of the first new vertex, -1 on failure */
int track_grow(Track *t, int add_groups, int add_verts);
int car_load(CarModel *c, const char *path);
void car_free(CarModel *c);
void car_packages_load(const char *base);
void car_make_clut(const CarModel *c, const uint32_t *col, int pkg, uint32_t *clut);   /* col: colours 1..4 */
void car_decal_font_load(const char *base);
TexRec *car_decal_make(int num, uint32_t body, int fw, int fh);   /* body 0xBBGGRR; NULL: no number */
static inline int car_decal_size(const CarModel *c, int *fw, int *fh) {   /* field size of the plates, 0: none */
    for (int i = 0; i < c->nbatches; i++)
        if (c->batches[i].flags & BATCH_DECAL) { *fw = c->batches[i].pad2 & 0xFFFF; *fh = c->batches[i].pad2 >> 16; return 1; }
    return 0;
}
/* palette for batch b: the paint / interior CLUT when the batch and its page take it, else 0 (page palette) */
static inline const uint32_t *batch_clut(const TexRec *t, unsigned flags, const uint32_t *clut) {
    if (!t || !(t->flags & TEX_PAINT)) return 0;
    if (flags & BATCH_PAINT) return clut;
    return 0;
}
void path_at(const Track *t, float s, float *pos, float *fwd);

/* ---- small math ---- */
void mat_identity(float *m);
void mat_lookat(float *m, const float *eye, const float *at, const float *up);
void mat_persp(float *m, float fovy_deg, float aspect, float n, float f);

#endif
