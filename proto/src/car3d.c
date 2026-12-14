/* 3D car in the front end (FE 3DCar controls: dealer, garage, used cars, quick race car selection, factory
 * driver, car compare). The original shows the selected car turning in its paint; here the converted race
 * model (LOD 0, the catalogue variant's body style) is drawn with the GE into the control's rectangle.
 * One model is cached; it is freed before a race is loaded. */
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>
#include <malloc.h>
#include <pspkernel.h>
#include <pspgu.h>
#include <pspiofilemgr.h>
#include "engine.h"
#include "car3d.h"

static CarModel s_m;
static int s_loaded;
static char s_key[64];
static uint32_t s_clut[256] __attribute__((aligned(64)));
static TexRec *s_decal;              /* race number texture of the shown car (car3d_decal) */
static int s_dnum = -1, s_dnum_want = -1, s_dbody = -1;
static uint32_t s_cur[5], s_want[5];   /* livery of the cached CLUT / the next draw: colours 1..4, package */
static int s_dirty = 1, s_have_liv;
static float s_miny;            /* lowest point of the cached car (LOD 0): it stands on the room floor */
static float s_box[4];          /* its footprint: min x, max x, min z, max z (the floor shadow) */
/* the previously shown car, kept for the dealer row's slide (the original draws it leaving, 0x4e8c70) */
static CarModel s_pm;
static int s_ploaded;
static uint32_t s_pclut[256] __attribute__((aligned(64)));
static float s_pminy, s_pbox[4];

/* the front end room (FEData/Models, tools/room_data.py): one cached */
typedef struct {
    float cam[3], xrot, fov, spin;
} RoomPar;
static CarModel s_room;
static int s_room_loaded;
static char s_room_key[16];
static RoomPar s_rp;

/* the track room's flip panels: the selected track's pictures (FEData/TrackArt/<track>Sp.fsh) */
static uint8_t *s_pic;
static TexRec *s_pics[8];
static int s_npics;
static char s_pic_key[32];
static float s_pic_t;

void car3d_free(void) {
    if (s_ploaded) car_free(&s_pm);
    s_ploaded = 0;
    if (s_loaded) car_free(&s_m);
    s_loaded = 0;
    s_key[0] = 0;
    if (s_room_loaded) car_free(&s_room);
    s_room_loaded = 0;
    s_room_key[0] = 0;
    free(s_pic);
    s_pic = NULL;
    s_npics = 0;
    s_pic_key[0] = 0;
}

/* trackpic_<name>.tex for an nfs5.trk track name: the file names are shortened (canyon -> cany), so the longest
   prefix of the name that has a file */
static void pics_load(const char *base, const char *track) {
    char nm[32];
    snprintf(nm, sizeof(nm), "%s", track ? track : "");
    for (char *c = nm; *c; c++) if (*c >= 'A' && *c <= 'Z') *c += 32;
    if (!strcmp(nm, s_pic_key)) return;
    free(s_pic);
    s_pic = NULL;
    s_npics = 0;
    snprintf(s_pic_key, sizeof(s_pic_key), "%s", nm);
    for (int n = strlen(nm); n >= 4; n--) {
        char p[320];
        snprintf(p, sizeof(p), "%sdata/fe/room/trackpic_%.*s.tex", base, n, nm);
        SceUID fd = sceIoOpen(p, PSP_O_RDONLY, 0);
        if (fd < 0) continue;
        uint32_t hdr[2];
        int size = sceIoLseek32(fd, 0, PSP_SEEK_END) - 8;
        sceIoLseek32(fd, 8, PSP_SEEK_SET);
        if (size > 0 && (s_pic = memalign(64, size)) != NULL && sceIoRead(fd, s_pic, size) == size) {
            sceIoLseek32(fd, 0, PSP_SEEK_SET);
            sceIoRead(fd, hdr, 8);
            uint8_t *q = s_pic;
            for (uint32_t k = 0; k < hdr[1] && k < 8 && q < s_pic + size; k++) {
                TexRec *t = (TexRec *)q;
                s_pics[s_npics++] = t;
                int rec = sizeof(TexRec) + t->w * t->h;
                q += (rec + 15) & ~15;
            }
            sceKernelDcacheWritebackRange(s_pic, size);
        }
        sceIoClose(fd);
        break;
    }
}

static int load(const char *base, const char *model, int style) {
    char key[64], p[320], m[32];
    snprintf(m, sizeof(m), "%s", model);
    for (char *c = m; *c; c++) if (*c >= 'A' && *c <= 'Z') *c += 32;
    snprintf(key, sizeof(key), "%s/%d", m, style);
    if (s_loaded && !strcmp(key, s_key)) return 0;
    /* only the old car: the room stays (freeing it here dropped the background for a frame on every car change
       and drew it from freed memory) */
    if (s_ploaded) car_free(&s_pm);
    s_ploaded = 0;
    if (s_loaded) {   /* keep it as the previous car (its CLUT and placement) */
        s_pm = s_m;
        s_ploaded = 1;
        memcpy(s_pclut, s_clut, sizeof(s_clut));
        sceKernelDcacheWritebackRange(s_pclut, sizeof(s_pclut));
        s_pminy = s_miny;
        memcpy(s_pbox, s_box, sizeof(s_box));
        memset(&s_m, 0, sizeof(s_m));
    }
    s_loaded = 0;
    s_key[0] = 0;
    snprintf(p, sizeof(p), "%sdata/cars/%s_s%d.car", base, m, style);
    SceUID fd = style > 0 ? sceIoOpen(p, PSP_O_RDONLY, 0) : -1;
    if (fd >= 0) sceIoClose(fd);
    else snprintf(p, sizeof(p), "%sdata/cars/%s.car", base, m);
    if (car_load(&s_m, p)) return -1;
    s_loaded = 1;
    s_miny = 0;
    s_box[0] = s_box[2] = 1e9f; s_box[1] = s_box[3] = -1e9f;
    for (uint32_t i = 0; i < s_m.lod_count[0]; i++) {
        const Batch *b = s_m.batches + s_m.lod_first[0] + i;
        for (uint32_t k = 0; k < b->count; k++) {
            const Vert *v = &s_m.verts[b->first + k];
            if (v->y < s_miny) s_miny = v->y;
            if (v->x < s_box[0]) s_box[0] = v->x;
            if (v->x > s_box[1]) s_box[1] = v->x;
            if (v->z < s_box[2]) s_box[2] = v->z;
            if (v->z > s_box[3]) s_box[3] = v->z;
        }
    }
    snprintf(s_key, sizeof(s_key), "%s", key);
    s_dirty = 1;   /* force a new CLUT */
    return 0;
}

/* camera right / up in world space (the view matrix's first two rows) for the reflection pass */
static float s_envb[6];
static void env_basis(const float *view) {
    for (int k = 0; k < 3; k++) { s_envb[k] = view[k * 4]; s_envb[3 + k] = view[k * 4 + 1]; }
}

/* reflection pass as in the race (scene.c emit_car, R3DSpecularTextureLayer 0x445520): the CarExtEnv / CarWindow
   batches of LOD 0 again with a sphere map, UV from the normal by the GE's environment mapping (lights 0/1 = camera
   right / up), added with the map's alpha; the current model matrix. The front end uses carcmn.fsh's own maps: FE
   (a showroom interior with ceiling lights) where the race takes the sky / ground spheres SPC2/3, FEDU (= SPC1, soft
   streaks) for SPC1 (user's PC screenshot: no sky or trees in the showroom paint) */
static void draw_env(const CarModel *m) {
    if (!m->env || !fx_tex(TFX_SPC1)) return;
    const Batch *b = m->batches + m->lod_first[0];
    int n = m->lod_count[0], on = 0;
    for (int i = 0; i < n; i++) {
        if (!(b[i].flags & BATCH_ENV) || (b[i].flags & BATCH_ROOF_DOWN)) continue;
        if (b[i].pad2 + b[i].count > m->nenv) continue;
        const TexRec *t = fx_tex(((b[i].flags >> 12) & 3) ? TFX_FE : TFX_SPC1);
        if (!t) continue;
        if (!on) {
            on = 1;
            ScePspFVector3 r = {s_envb[0], s_envb[1], s_envb[2]}, u = {s_envb[3], s_envb[4], s_envb[5]};
            sceGuLight(0, GU_DIRECTIONAL, GU_DIFFUSE, &r);
            sceGuLight(1, GU_DIRECTIONAL, GU_DIFFUSE, &u);
            sceGuTexMapMode(GU_ENVIRONMENT_MAP, 0, 1);
            sceGuEnable(GU_TEXTURE_2D);
            sceGuEnable(GU_BLEND);
            sceGuBlendFunc(GU_ADD, GU_SRC_ALPHA, GU_FIX, 0, 0xFFFFFF);
            sceGuDisable(GU_ALPHA_TEST);
            sceGuDepthMask(GU_TRUE);
            sceGuAmbientColor(0xFFFFFFFFu);   /* material colour (no vertex colour) */
        }
        sceGuClutLoad(32, t->pal);
        sceGuTexImage(0, t->w, t->h, t->w, tex_pixels(t));
        sceGuTexFlush();
        sceGuDrawArray(GU_TRIANGLES, GU_NORMAL_8BIT | GU_VERTEX_32BITF | GU_TRANSFORM_3D, b[i].count, NULL,
                       m->env + b[i].pad2);
    }
    if (on) {
        sceGuTexMapMode(GU_TEXTURE_COORDS, 0, 1);
        sceGuBlendFunc(GU_ADD, GU_SRC_ALPHA, GU_ONE_MINUS_SRC_ALPHA, 0, 0);
        sceGuDepthMask(GU_FALSE);
        sceGuDisable(GU_BLEND);
    }
}

/* opaque batches (depth write), then the translucent ones; paint = use the paint CLUT on CarExt batches */
static void draw_model_ex(const CarModel *m, int paint, const uint32_t *clut, const TexRec *decal) {
    const Batch *b = m->batches + m->lod_first[0];
    int n = m->lod_count[0];
    for (int pass = 0; pass < 2; pass++) {
        if (pass == 0) { sceGuDisable(GU_BLEND); sceGuDepthMask(GU_FALSE); }
        else { sceGuEnable(GU_BLEND); sceGuDisable(GU_ALPHA_TEST); sceGuDepthMask(GU_TRUE); }   /* soft rims */
        for (int i = 0; i < n; i++) {
            if (((b[i].flags & BATCH_BLEND) != 0) != pass || (b[i].flags & BATCH_ROOF_DOWN)) continue;
            if (pass == 0) {
                if (b[i].flags & BATCH_CUTOUT) sceGuEnable(GU_ALPHA_TEST);
                else sceGuDisable(GU_ALPHA_TEST);
            }
            if ((b[i].flags & BATCH_DECAL) && !(paint && decal)) continue;
            const TexRec *t = (b[i].flags & BATCH_DECAL) ? decal
                            : (b[i].page >= 0 && b[i].page < m->npages) ? m->pages[b[i].page] : NULL;
            if (t) {
                sceGuEnable(GU_TEXTURE_2D);
                const void *pal = paint && (t->flags & TEX_PAINT) && (b[i].flags & BATCH_PAINT) ? (const void *)clut : (const void *)t->pal;
                sceGuClutLoad(32, pal);
                sceGuTexImage(0, t->w, t->h, t->w, tex_pixels(t));
                sceGuTexFlush();
            } else sceGuDisable(GU_TEXTURE_2D);
            sceGuDrawArray(GU_TRIANGLES, GU_TEXTURE_32BITF | GU_COLOR_8888 | GU_VERTEX_32BITF | GU_TRANSFORM_3D,
                           b[i].count, NULL, m->verts + b[i].first);
        }
        if (pass == 0) draw_env(m);   /* onto the opaque body, before the glass */
    }
}

static void draw_model(const CarModel *m, int paint) { draw_model_ex(m, paint, s_clut, s_decal); }

static void gu_3d_state(void) {
    sceGuClearDepth(0);
    sceGuClear(GU_DEPTH_BUFFER_BIT);
    sceGuEnable(GU_DEPTH_TEST);
    sceGuDisable(GU_FOG);
    sceGuShadeModel(GU_SMOOTH);
    sceGuEnable(GU_TEXTURE_2D);
    sceGuTexMode(GU_PSM_T8, 0, 0, 1);
    sceGuClutMode(GU_PSM_8888, 0, 0xff, 0);
    sceGuTexFunc(GU_TFX_MODULATE, GU_TCC_RGBA);
    sceGuTexFilter(GU_LINEAR, GU_LINEAR);
    sceGuTexWrap(GU_REPEAT, GU_REPEAT);
    sceGuAlphaFunc(GU_GREATER, 0x80, 0xff);
}

static void gu_2d_state(void) {
    float id[16];
    mat_identity(id);
    sceGuSetMatrix(GU_MODEL, (ScePspFMatrix4 *)id);
    sceGuViewport(2048, 2048, SCR_W, SCR_H);
    sceGuScissor(0, 0, SCR_W, SCR_H);
    sceGuDisable(GU_DEPTH_TEST);
    sceGuDisable(GU_ALPHA_TEST);
    sceGuEnable(GU_BLEND);
    sceGuShadeModel(GU_FLAT);
}

void car3d_livery(const uint32_t *col, int pkg) {
    memcpy(s_want, col, 16);
    s_want[4] = (uint32_t)pkg;
    s_have_liv = 1;
}

void car3d_decal(int num) { s_dnum_want = num; }

/* the race number texture for the next draw (rebuilt when the number, the body colour or the model changes) */
static void set_decal(uint32_t body) {
    int num = s_dnum_want, fw, fh;
    s_dnum_want = -1;
    if (num < 0 || !car_decal_size(&s_m, &fw, &fh)) num = -1;
    if (num == s_dnum && (int)body == s_dbody && !s_dirty) return;
    free(s_decal);
    s_decal = num >= 0 ? car_decal_make(num, body, fw, fh) : NULL;
    s_dnum = num;
    s_dbody = (int)body;
}

/* the paint CLUT: the livery given by car3d_livery for this draw, else body colour `paint` everywhere */
static void set_paint(uint32_t paint) {
    uint32_t w[5] = {paint & 0xFFFFFF, paint & 0xFFFFFF, paint & 0xFFFFFF, 0x646362, 0};
    if (s_have_liv) memcpy(w, s_want, sizeof(w));
    s_have_liv = 0;
    set_decal(w[0]);
    if (s_dirty || memcmp(w, s_cur, sizeof(w))) {
        car_make_clut(&s_m, w, (int)w[4], s_clut);
        sceKernelDcacheWritebackRange(s_clut, sizeof(s_clut));
        memcpy(s_cur, w, sizeof(w));
        s_dirty = 0;
    }
}

static int room_load(const char *base, const char *room) {
    if (s_room_loaded && !strcmp(room, s_room_key)) return 0;
    if (s_room_loaded) car_free(&s_room);
    s_room_loaded = 0;
    s_room_key[0] = 0;
    char p[320], line[160];
    snprintf(p, sizeof(p), "%sdata/fe/room/rooms.txt", base);
    FILE *f = fopen(p, "r");
    if (!f) return -1;
    int found = 0;
    while (fgets(line, sizeof(line), f)) {
        char nm[16];
        RoomPar r;
        if (line[0] == '#') continue;
        if (sscanf(line, "%15s %f %f %f %f %f %f", nm, &r.cam[0], &r.cam[1], &r.cam[2], &r.xrot, &r.fov, &r.spin) == 7 &&
            !strcmp(nm, room)) { s_rp = r; found = 1; break; }
    }
    fclose(f);
    if (!found) return -1;
    snprintf(p, sizeof(p), "%sdata/fe/room/%s.car", base, room);
    if (car_load(&s_room, p)) return -1;
    s_room_loaded = 1;
    snprintf(s_room_key, sizeof(s_room_key), "%s", room);
    return 0;
}

/* The GE drops triangles that cross the near plane or leave its guard band (see CLAUDE.md), and the rooms are
   big triangles around the camera: clip them on the CPU against the near plane and the frustum sides widened
   x4 (a few hundred to a thousand triangles per frame). */
typedef struct { float n[3], d; } RPlane;
static RPlane s_pl[5];
static int s_npl;

static float rp_dist(const RPlane *p, const Vert *v) { return p->n[0] * v->x + p->n[1] * v->y + p->n[2] * v->z + p->d; }

static void rp_lerp(Vert *o, const Vert *a, const Vert *b, float t) {
    o->u = a->u + (b->u - a->u) * t; o->v = a->v + (b->v - a->v) * t;
    o->x = a->x + (b->x - a->x) * t; o->y = a->y + (b->y - a->y) * t; o->z = a->z + (b->z - a->z) * t;
    uint32_t c = 0;
    for (int k = 0; k < 32; k += 8) {
        float ca = (a->c >> k) & 255, cb = (b->c >> k) & 255;
        c |= (uint32_t)(ca + (cb - ca) * t + 0.5f) << k;
    }
    o->c = c;
}

static void room_planes(const float *eye, const float *fwd, float fov, float aspect) {
    float up0[3] = {0, 1, 0}, r[3], u[3];
    r[0] = fwd[1] * up0[2] - fwd[2] * up0[1]; r[1] = fwd[2] * up0[0] - fwd[0] * up0[2]; r[2] = fwd[0] * up0[1] - fwd[1] * up0[0];
    float l = sqrtf(r[0] * r[0] + r[1] * r[1] + r[2] * r[2]);
    for (int k = 0; k < 3; k++) r[k] /= l;
    u[0] = r[1] * fwd[2] - r[2] * fwd[1]; u[1] = r[2] * fwd[0] - r[0] * fwd[2]; u[2] = r[0] * fwd[1] - r[1] * fwd[0];
    float tv = tanf(fov * 0.5f * 3.14159265f / 180.0f) * 4.0f, th = tv * aspect;
    const float near = 0.35f;
    float nn[5][3];
    for (int k = 0; k < 3; k++) {
        nn[0][k] = fwd[k];
        nn[1][k] = fwd[k] * th - r[k]; nn[2][k] = fwd[k] * th + r[k];
        nn[3][k] = fwd[k] * tv - u[k]; nn[4][k] = fwd[k] * tv + u[k];
    }
    for (int i = 0; i < 5; i++) {
        for (int k = 0; k < 3; k++) s_pl[i].n[k] = nn[i][k];
        s_pl[i].d = -(nn[i][0] * eye[0] + nn[i][1] * eye[1] + nn[i][2] * eye[2]) - (i == 0 ? near : 0);
    }
    s_npl = 5;
}

/* clipped room vertices of the current frame (the display list is too small for them); the FE waits for the
   GE every frame, so the buffer is reused from the start each frame */
#define ROOM_VBUF 9000
static Vert s_rvbuf[ROOM_VBUF] __attribute__((aligned(64)));
static int s_rvused;

/* clipped triangles of one batch; returns the vertex count */
static int room_clip(const Vert *v, int n, Vert **out) {
    Vert *buf = s_rvbuf + s_rvused;
    int cap = ROOM_VBUF - s_rvused;
    int m = 0;
    for (int t = 0; t + 2 < n; t += 3) {
        const Vert *a = v + t;
        int all_in = 1, all_out = 0;
        for (int i = 0; i < s_npl && all_in; i++) {
            float d0 = rp_dist(&s_pl[i], a), d1 = rp_dist(&s_pl[i], a + 1), d2 = rp_dist(&s_pl[i], a + 2);
            if (d0 < 0 && d1 < 0 && d2 < 0) { all_out = 1; all_in = 0; }
            else if (d0 < 0 || d1 < 0 || d2 < 0) all_in = 0;
        }
        if (all_out) continue;
        if (all_in) {
            if (m + 3 > cap) break;
            buf[m++] = a[0]; buf[m++] = a[1]; buf[m++] = a[2];
            continue;
        }
        Vert p0[12], p1[12];
        Vert *in = p0, *tmp = p1;
        int cnt = 3;
        in[0] = a[0]; in[1] = a[1]; in[2] = a[2];
        for (int i = 0; i < s_npl && cnt >= 3; i++) {
            int k = 0;
            for (int j = 0; j < cnt; j++) {
                const Vert *A = &in[j], *B = &in[(j + 1) % cnt];
                float da = rp_dist(&s_pl[i], A), db = rp_dist(&s_pl[i], B);
                if (da >= 0) tmp[k++] = *A;
                if ((da >= 0) != (db >= 0) && k < 12) rp_lerp(&tmp[k++], A, B, da / (da - db));
            }
            cnt = k;
            Vert *sw = in; in = tmp; tmp = sw;
        }
        for (int j = 1; j + 1 < cnt; j++) {
            if (m + 3 > cap) break;
            buf[m++] = in[0]; buf[m++] = in[j]; buf[m++] = in[j + 1];
        }
    }
    *out = buf;
    s_rvused += m;
    sceKernelDcacheWritebackRange(buf, m * sizeof(Vert));
    return m;
}

const FeImg *g_room_film;

/* track room (0x4ea9b0): the panel wall is a trivision sign. Every slat is a triangular prism with the picture's
   strip on each face (pages 2..4 of the original, each holding another picture); after 512 ticks (4 s) of the
   128 Hz timer all slats turn a third about their x axis in 64 ticks (0.5 s) to the next face, whose page has been
   loaded with the next picture meanwhile. A track change turns the room a quarter (the wall is drawn on four
   sides) at 1/350 turn per tick (0.68 s per quarter) and restarts the pictures. */
static int s_flip_n, s_flipping, s_turn_q, s_tr_sel = -1;
static float s_flip_t0 = -1, s_turn, s_now;
void car3d_room_turn(int dir) {
    s_turn_q += dir > 0 ? 1 : -1;
    s_flip_n = 0;
    s_flipping = 1;      /* the original starts a flip at once with the new track's pictures */
    s_flip_t0 = s_now;
}
static float flip_angle(float t) {   /* slat angle in turns */
    if (s_flip_t0 < 0) s_flip_t0 = t;
    if (!s_flipping && t - s_flip_t0 > 4.0f) { s_flipping = 1; s_flip_t0 = t; }
    float f = 0;
    if (s_flipping) {
        f = (t - s_flip_t0) * 2.0f;
        if (f >= 1) { s_flip_n++; s_flipping = 0; s_flip_t0 = t; f = 0; }
    }
    return (s_flip_n + f) * 0.3334f;
}
static float s_flip_a;
/* picture shown on slat face f (0..2): of the flips n-1, n, n+1 the one on that face */
static const TexRec *flip_pic(int f) {
    for (int c = s_flip_n - 1; c <= s_flip_n + 1; c++)
        if (((c % 3) + 3) % 3 == f) return s_pics[((c % s_npics) + s_npics) % s_npics];
    return s_pics[0];
}

static void room_draw(const CarModel *rm, int from, int to, int blended) {
    const Batch *b = rm->batches;
    for (int i = from; i < to; i++) {
        if (s_tr_sel >= 0 && (s_tr_sel ? b[i].part == 0 : b[i].part != 0)) continue;   /* track room: floor / wall */
        const TexRec *t = (b[i].page >= 0 && b[i].page < rm->npages) ? rm->pages[b[i].page] : NULL;
        const Vert *src = rm->verts + b[i].first;
        static Vert slat[64];
        if (b[i].part == 5 && b[i].count <= 64) {   /* garage fan: turns about z through its pivot (pad2 = turns/s) */
            float sp;
            memcpy(&sp, &b[i].pad2, 4);
            float a = s_pic_t * sp * 6.2831853f, c = cosf(a), sn = sinf(a);
            for (uint32_t k = 0; k < b[i].count; k++) {
                Vert o = src[k];
                float x = o.x - b[i].px, y = o.y - b[i].py;
                o.x = b[i].px + x * c - y * sn;
                o.y = b[i].py + x * sn + y * c;
                slat[k] = o;
            }
            src = slat;
        }
        if ((b[i].flags & 16) && s_npics) {
            t = b[i].part >= 1 && b[i].part <= 3 ? flip_pic(b[i].part - 1) : s_pics[0];
            if (b[i].part >= 1 && b[i].part <= 3 && b[i].count <= 64) {   /* turn the slat about its x axis */
                float a = -s_flip_a * 6.2831853f, c = cosf(a), sn = sinf(a);
                for (uint32_t k = 0; k < b[i].count; k++) {
                    Vert o = src[k];
                    float y = o.y - b[i].py, z = o.z - b[i].pz;
                    o.y = b[i].py + y * c - z * sn;
                    o.z = b[i].pz + y * sn + z * c;
                    slat[k] = o;
                }
                src = slat;
            }
        }
        const FeImg *film = (b[i].flags & 32) ? g_room_film : NULL;
        if (film) {   /* the film frame (ABGR, rows of bw) as the page's top-left texels, as the original copies it */
            sceKernelDcacheWritebackRange(film->px, (unsigned)film->bw * film->h * 4);
            sceGuEnable(GU_TEXTURE_2D);
            sceGuTexMode(GU_PSM_8888, 0, 0, 0);
            sceGuTexImage(0, 256, 256, film->bw, film->px);
            sceGuTexFlush();
            if (!blended) sceGuDisable(GU_ALPHA_TEST);
            Vert *cv;
            int m = room_clip(rm->verts + b[i].first, b[i].count, &cv);
            if (m > 0)
                sceGuDrawArray(GU_TRIANGLES, GU_TEXTURE_32BITF | GU_COLOR_8888 | GU_VERTEX_32BITF | GU_TRANSFORM_3D,
                               m, NULL, cv);
            sceGuTexMode(GU_PSM_T8, 0, 0, 1);
            continue;
        }
        if (t) {
            sceGuEnable(GU_TEXTURE_2D);
            sceGuClutLoad(32, t->pal);
            sceGuTexImage(0, t->w, t->h, t->w, tex_pixels(t));
            sceGuTexFlush();
        } else sceGuDisable(GU_TEXTURE_2D);
        if (!blended) {
            if (t && (t->flags & 1)) sceGuEnable(GU_ALPHA_TEST); else sceGuDisable(GU_ALPHA_TEST);
        }
        Vert *cv;
        int m = room_clip(src, b[i].count, &cv);
        if (m > 0)
            sceGuDrawArray(GU_TRIANGLES, GU_TEXTURE_32BITF | GU_COLOR_8888 | GU_VERTEX_32BITF | GU_TRANSFORM_3D,
                           m, NULL, cv);
    }
}

/* dealer showroom row (0x4e8c70 / update 0x4e93b0): one segment per car of the dealer list at steps of XOff 10.53 /
   ZOff -2.1 (constructor 0x4e89f0; z negated here), dealer2a at the first car, dealer2c at the last, dealer2b
   between; when the car changes by one the row slides to the new platform in 2 s (256 ticks of the 128 Hz timer; to a lower index: sideways
   in the first 60 %, then forward; to a higher one: forward in the first 40 %, then sideways). The previous car
   (kept by load() with its CLUT) leaves on its own platform meanwhile, as in the original. */
static CarModel s_dseg[2];
static int s_dseg_loaded, s_row_want = -1, s_row_n, s_row_idx = -1, s_row_dir;
static float s_row_t0 = -1e9f;
#define DEALER_XOFF 10.53f
#define DEALER_ZOFF (-2.1f)
void car3d_room_row(int idx, int n) { s_row_want = idx; s_row_n = n; }
static void dealer_load(const char *base) {
    if (s_dseg_loaded) return;
    char p[320];
    for (int k = 0; k < 2; k++) {
        snprintf(p, sizeof(p), "%sdata/fe/room/dealer_%c.car", base, 'b' + k);
        if (car_load(&s_dseg[k], p)) { if (k) car_free(&s_dseg[0]); return; }
    }
    s_dseg_loaded = 1;
}
/* the row's slide offset (original space) for the time t; *k0..*k1 = the segments to draw */
static void dealer_slide(float t, float *sx, float *sz, int *k0, int *k1) {
    float tt = (t - s_row_t0) / 2.0f;   /* 256 ticks of the 128 Hz game timer */
    *sx = *sz = 0;
    *k0 = -1;
    *k1 = 1;
    if (tt < 0 || tt >= 1 || !s_row_dir) return;
    if (s_row_dir > 0) {   /* old - new = 1 */
        float h = (tt < 0.6f ? tt : 0.6f) * (1.0f / 0.6f), u = (tt - 0.6f) * 2.5f;
        u = u < 0 ? 0 : u > 1 ? 1 : u;
        *sx = -(1 - h) * DEALER_XOFF;
        *sz = -(1 - u) * DEALER_ZOFF;
        *k1 = 2;
    } else {
        float h = (tt < 0.4f ? tt : 0.4f) * 2.5f, u = (tt - 0.4f) * (1.0f / 0.6f);
        u = u < 0 ? 0 : u > 1 ? 1 : u;
        *sx = (1 - u) * DEALER_XOFF;
        *sz = (1 - h) * DEALER_ZOFF;
        *k0 = -2;
    }
}

/* full-screen room with the car in its centre (before the layout's background, which is transparent where the
   room shows). The original turns the view about the car (YRot = time / Spin, 0x4e9ff0); the camera stands at
   -(X, Y, Z) of the room parameters (world translation), here mirrored in z like the models. */
/* model matrix of a room copy (translation, yaw) and the clip planes in its own space */
static float s_pic_t0;
static void seg_begin(const float *eye, const float *fwd, float fov, const float *o, float yaw, float *mm) {
    float c = cosf(yaw), sn = sinf(yaw);
    /* world = local * M (rows): x_w = x c + z sn, z_w = -x sn + z c; local = inverse */
    float ex = eye[0] - o[0], ez = eye[2] - o[2];
    float e2[3] = {ex * c - ez * sn, eye[1], ex * sn + ez * c};
    float f2[3] = {fwd[0] * c - fwd[2] * sn, fwd[1], fwd[0] * sn + fwd[2] * c};
    room_planes(e2, f2, fov, (float)SCR_W / SCR_H);
    mat_identity(mm);
    mm[0] = c; mm[2] = -sn; mm[8] = sn; mm[10] = c;
    mm[12] = o[0]; mm[14] = o[2];
    sceGuSetMatrix(GU_MODEL, (ScePspFMatrix4 *)mm);
}

static void room_car(const CarModel *m, const uint32_t *clut, const TexRec *decal, float miny, const float *box,
                     float cyaw, float ox, float oz) {
    float mm[16];
    {
        mat_identity(mm);
        float c = cosf(cyaw), sn = sinf(cyaw);
        mm[0] = c; mm[2] = -sn; mm[8] = sn; mm[10] = c;
        /* floor shadow: the original projects FESH of Render/common.fsh (black, alpha 187) over the car's box
           footprint onto the room (0x4e9d82: texture matrix 1 / (2 half x), 1 / (2 half z), offset 0.5). Here the
           race shadow's SHAD texture (rounded corners, soft rim; user's choice) on a quad on the floor under the
           car, untextured black if it is missing */
        mm[13] = 0.015f;
        mm[12] = ox; mm[14] = oz;   /* dealer row sliding */
        sceGuSetMatrix(GU_MODEL, (ScePspFMatrix4 *)mm);
        static Vert sq[6] __attribute__((aligned(16)));
        const TexRec *shad = fx_tex(TFX_SHAD);
        const float x0 = box[0], x1 = box[1], z0 = box[2], z1 = box[3];
        const float q[4][2] = {{x0, z0}, {x1, z0}, {x1, z1}, {x0, z1}};
        static const int ord[6] = {0, 1, 2, 0, 2, 3};
        for (int k = 0; k < 6; k++) {
            sq[k].u = (ord[k] == 1 || ord[k] == 2) ? 1.0f : 0.0f; sq[k].v = ord[k] >= 2 ? 1.0f : 0.0f;
            sq[k].c = shad ? 0xFFFFFFFFu : 0xBB000000u;
            sq[k].x = q[ord[k]][0]; sq[k].y = 0; sq[k].z = q[ord[k]][1];
        }
        sceKernelDcacheWritebackRange(sq, sizeof(sq));
        if (shad) {
            sceGuEnable(GU_TEXTURE_2D);
            sceGuClutLoad(32, shad->pal);
            sceGuTexImage(0, shad->w, shad->h, shad->w, tex_pixels(shad));
            sceGuTexFlush();
        } else sceGuDisable(GU_TEXTURE_2D);
        sceGuDisable(GU_ALPHA_TEST);   /* the soft rim lies below the alpha test's 0x80 */
        sceGuEnable(GU_BLEND);
        sceGuDepthMask(GU_TRUE);
        sceGuDrawArray(GU_TRIANGLES, GU_TEXTURE_32BITF | GU_COLOR_8888 | GU_VERTEX_32BITF | GU_TRANSFORM_3D, 6, NULL, sq);
        sceGuDepthMask(GU_FALSE);
        sceGuDisable(GU_BLEND);
        mm[13] = -miny;
        sceGuSetMatrix(GU_MODEL, (ScePspFMatrix4 *)mm);
        draw_model_ex(m, 1, clut, decal);
        mat_identity(mm);
        sceGuSetMatrix(GU_MODEL, (ScePspFMatrix4 *)mm);
    }
}

int car3d_room(const char *base, const char *room, const char *model, int style, uint32_t paint, const char *track,
               float t) {
    if (!room || !room[0] || room_load(base, room)) return 0;
    int car = model && model[0] && !load(base, model, style);
    if (car) set_paint(paint);
    if (!strcmp(room, "track")) pics_load(base, track);
    s_pic_t = t;
    /* Spin > 0: the view turns about the car; < 0: the car turns on its platform; 0: fixed view */
    float yaw = s_rp.spin > 0 ? t / s_rp.spin * 6.2831853f : 0;
    float cyaw = s_rp.spin < 0 ? t / -s_rp.spin * 6.2831853f : 0;
    float cy = cosf(yaw), sy = sinf(yaw);
    float ex = -s_rp.cam[0], ey = -s_rp.cam[1], ez = s_rp.cam[2];   /* camera (z mirrored) */
    float pitch = s_rp.xrot;
    /* turning views: a 35 % wider view than the original's 4:3 framing, so the car's bottom is not cut while it
       turns on the 16:9 screen (user, 2026-12-11; moving the camera back put it behind the garage pillars) */
    float fov = s_rp.fov;
    if (s_rp.spin != 0) fov = 2.0f * atanf(1.35f * tanf(fov * 0.5f * 3.14159265f / 180.0f)) * 180.0f / 3.14159265f;
    float eye[3] = {ex * cy + ez * sy, ey, -ex * sy + ez * cy};
    float dx = -sy, dz = -cy;                                         /* looks at the room centre, level */
    float at[3] = {eye[0] + dx * cosf(pitch), eye[1] + sinf(pitch), eye[2] + dz * cosf(pitch)};
    float up[3] = {0, 1, 0};
    float view[16], proj[16], mm[16];
    mat_lookat(view, eye, at, up);
    mat_persp(proj, fov, (float)SCR_W / SCR_H, 0.3f, 120.0f);
    sceGuViewport(2048, 2048, SCR_W, SCR_H);
    sceGuScissor(0, 0, SCR_W, SCR_H);
    sceGuSetMatrix(GU_PROJECTION, (ScePspFMatrix4 *)proj);
    sceGuSetMatrix(GU_VIEW, (ScePspFMatrix4 *)view);
    env_basis(view);
    gu_3d_state();
    mat_identity(mm);
    sceGuSetMatrix(GU_MODEL, (ScePspFMatrix4 *)mm);
    sceGuDisable(GU_ALPHA_TEST);
    sceGuDisable(GU_CULL_FACE);   /* the rooms are seen from inside and not consistently wound */
    /* the room's opaque part, then the car, then the room's light casts and glass */
    float fwd[3] = {at[0] - eye[0], at[1] - eye[1], at[2] - eye[2]};
    s_rvused = 0;
    /* segments: the room alone, or the dealer row around the selected car */
    int row = !strcmp(room, "dealer") && s_row_want >= 0;
    if (row) dealer_load(base);
    if (row && !s_dseg_loaded) row = 0;
    float sx = 0, sz = 0;
    int k0 = 0, k1 = 0;
    if (row) {
        if (s_row_idx >= 0 && s_row_want != s_row_idx) {
            int d = s_row_idx - s_row_want;
            s_row_dir = d == 1 ? 1 : d == -1 ? -1 : 0;
            s_row_t0 = t;
        }
        s_row_idx = s_row_want;
        dealer_slide(t, &sx, &sz, &k0, &k1);
    } else s_row_idx = -1;
    s_row_want = -1;
    const CarModel *seg[5];
    float so[5][3];
    int nseg = 0;
    float syaw[5] = {0};
    int ssel[5] = {-1, -1, -1, -1, -1};
    s_now = t;
    if (!strcmp(room, "track")) {   /* floor turned by the room's yaw, the wall on its four sides */
        s_flip_a = flip_angle(t);
        float target = s_turn_q * 0.25f, step = (t - s_pic_t0) * 128.0f / 350.0f;
        if (step < 0 || step > 0.25f) step = 0.25f;
        if (s_turn < target) s_turn = s_turn + step > target ? target : s_turn + step;
        else if (s_turn > target) s_turn = s_turn - step < target ? target : s_turn - step;
        for (int k = 0; k < 5; k++) {
            float y = (s_turn + (k ? (k - 1) * 0.25f : 0)) * 6.2831853f;
            /* the camera stands in the opposite wall (at 6.2 m, the wall 5.5..6.4 m from the centre): a copy turned
               behind it would put its slats right before the eye (the original's near plane / culling hides it) */
            if (k && cosf(y) < -0.75f) continue;
            seg[nseg] = &s_room;
            so[nseg][0] = so[nseg][1] = so[nseg][2] = 0;
            syaw[nseg] = y;
            ssel[nseg] = k ? 1 : 0;
            nseg++;
        }
    } else
    for (int k = k0; k <= k1; k++) {
        int j = s_row_idx + k;
        if (row && j < 0) continue;
        seg[nseg] = !row || j == 0 ? &s_room : j >= s_row_n - 1 ? &s_dseg[1] : &s_dseg[0];
        so[nseg][0] = sx + k * DEALER_XOFF;
        so[nseg][1] = 0;
        so[nseg][2] = -(sz + k * DEALER_ZOFF);
        nseg++;
    }
    s_pic_t0 = t;
    sceGuDisable(GU_BLEND);
    sceGuDepthMask(GU_FALSE);
    for (int g = 0; g < nseg; g++) {
        const Batch *b = seg[g]->batches;
        int nb = seg[g]->lod_count[0], nop = 0;
        while (nop < nb && !(b[nop].flags & BATCH_BLEND)) nop++;
        seg_begin(eye, fwd, fov, so[g], syaw[g], mm);
        s_tr_sel = ssel[g];
        /* the wall's four copies: back faces culled as in the original (the copy behind the camera is seen from
           its back); the wall data is wound consistently, the floor and the other rooms are not */
        if (ssel[g] == 1) { sceGuFrontFace(GU_CW); sceGuEnable(GU_CULL_FACE); } else sceGuDisable(GU_CULL_FACE);
        room_draw(seg[g], 0, nop, 0);
    }
    s_tr_sel = -1;
    sceGuDisable(GU_CULL_FACE);
    if (car) room_car(&s_m, s_clut, s_decal, s_miny, s_box, cyaw, sx, -sz);
    /* dealer row: the previous car leaves on its platform (old - new = s_row_dir segments along the row) */
    if (car && row && s_row_dir && s_ploaded && t - s_row_t0 < 2.0f)
        room_car(&s_pm, s_pclut, NULL, s_pminy, s_pbox, cyaw, sx + s_row_dir * DEALER_XOFF,
                 -(sz + s_row_dir * DEALER_ZOFF));
    sceGuDepthMask(GU_TRUE);
    sceGuEnable(GU_BLEND);
    sceGuDisable(GU_ALPHA_TEST);
    for (int g = 0; g < nseg; g++) {
        const Batch *b = seg[g]->batches;
        int nb = seg[g]->lod_count[0], nop = 0;
        while (nop < nb && !(b[nop].flags & BATCH_BLEND)) nop++;
        seg_begin(eye, fwd, fov, so[g], syaw[g], mm);
        s_tr_sel = ssel[g];
        /* the wall's four copies: back faces culled as in the original (the copy behind the camera is seen from
           its back); the wall data is wound consistently, the floor and the other rooms are not */
        if (ssel[g] == 1) { sceGuFrontFace(GU_CW); sceGuEnable(GU_CULL_FACE); } else sceGuDisable(GU_CULL_FACE);
        room_draw(seg[g], nop, nb, 1);
    }
    s_tr_sel = -1;
    sceGuDisable(GU_CULL_FACE);
    mat_identity(mm);
    sceGuSetMatrix(GU_MODEL, (ScePspFMatrix4 *)mm);
    sceGuDepthMask(GU_FALSE);
    gu_2d_state();
    return 1;
}

void car3d_draw(const char *base, const char *model, int style, uint32_t paint, int x, int y, int w, int h,
                float angle) {
    if (!model || !model[0] || w <= 0 || h <= 0) return;
    if (load(base, model, style)) return;
    set_paint(paint);

    /* camera: front three-quarter view from slightly above; the car turns about its vertical axis */
    float r = s_m.radius > 0.5f ? s_m.radius : 2.3f;
    float dist = r * 2.6f;
    float eye[3] = {0, r * 0.55f, dist}, at[3] = {0, 0.45f, 0}, up[3] = {0, 1, 0};
    float view[16], proj[16], model_m[16];
    mat_lookat(view, eye, at, up);
    mat_persp(proj, 30.0f, (float)w / h, 0.5f, 100.0f);
    mat_identity(model_m);
    float c = cosf(angle), s = sinf(angle);
    model_m[0] = c; model_m[2] = -s; model_m[8] = s; model_m[10] = c;

    /* the control's rectangle as viewport */
    sceGuViewport(2048 - SCR_W / 2 + x + w / 2, 2048 - SCR_H / 2 + y + h / 2, w, h);
    sceGuScissor(x, y, x + w, y + h);
    sceGuSetMatrix(GU_PROJECTION, (ScePspFMatrix4 *)proj);
    sceGuSetMatrix(GU_VIEW, (ScePspFMatrix4 *)view);
    sceGuSetMatrix(GU_MODEL, (ScePspFMatrix4 *)model_m);
    env_basis(view);
    gu_3d_state();

    draw_model(&s_m, 1);
    sceGuDepthMask(GU_FALSE);
    gu_2d_state();
}
