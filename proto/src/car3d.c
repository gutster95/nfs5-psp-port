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
static uint32_t s_paint = 0xFFFFFFFF;
static float s_miny;            /* lowest point of the cached car (LOD 0): it stands on the room floor */
static float s_box[4];          /* its footprint: min x, max x, min z, max z (the floor shadow) */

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
    if (s_loaded) car_free(&s_m);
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
    s_paint = 0;   /* force a new CLUT */
    return 0;
}

/* opaque batches (depth write), then the translucent ones; paint = use the paint CLUT on CarExt batches */
static void draw_model(const CarModel *m, int paint) {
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
            const TexRec *t = (b[i].page >= 0 && b[i].page < m->npages) ? m->pages[b[i].page] : NULL;
            if (t) {
                sceGuEnable(GU_TEXTURE_2D);
                const void *pal = paint && (t->flags & TEX_PAINT) && (b[i].flags & BATCH_PAINT) ? (const void *)s_clut : (const void *)t->pal;
                sceGuClutLoad(32, pal);
                sceGuTexImage(0, t->w, t->h, t->w, tex_pixels(t));
                sceGuTexFlush();
            } else sceGuDisable(GU_TEXTURE_2D);
            sceGuDrawArray(GU_TRIANGLES, GU_TEXTURE_32BITF | GU_COLOR_8888 | GU_VERTEX_32BITF | GU_TRANSFORM_3D,
                           b[i].count, NULL, m->verts + b[i].first);
        }
    }
}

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

static void set_paint(uint32_t paint) {
    paint |= 0xFF000000u;
    if (paint != s_paint) {
        car_make_clut(&s_m, paint, s_clut);
        sceKernelDcacheWritebackRange(s_clut, sizeof(s_clut));
        s_paint = paint;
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

static void room_draw(int from, int to, int blended) {
    const Batch *b = s_room.batches;
    for (int i = from; i < to; i++) {
        const TexRec *t = (b[i].page >= 0 && b[i].page < s_room.npages) ? s_room.pages[b[i].page] : NULL;
        if ((b[i].flags & 16) && s_npics) t = s_pics[(int)(s_pic_t / 4.0f) % s_npics];   /* next picture every 4 s */
        const FeImg *film = (b[i].flags & 32) ? g_room_film : NULL;
        if (film) {   /* the film frame (ABGR, rows of bw) as the page's top-left texels, as the original copies it */
            sceKernelDcacheWritebackRange(film->px, (unsigned)film->bw * film->h * 4);
            sceGuEnable(GU_TEXTURE_2D);
            sceGuTexMode(GU_PSM_8888, 0, 0, 0);
            sceGuTexImage(0, 256, 256, film->bw, film->px);
            sceGuTexFlush();
            if (!blended) sceGuDisable(GU_ALPHA_TEST);
            Vert *cv;
            int m = room_clip(s_room.verts + b[i].first, b[i].count, &cv);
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
        int m = room_clip(s_room.verts + b[i].first, b[i].count, &cv);
        if (m > 0)
            sceGuDrawArray(GU_TRIANGLES, GU_TEXTURE_32BITF | GU_COLOR_8888 | GU_VERTEX_32BITF | GU_TRANSFORM_3D,
                           m, NULL, cv);
    }
}

/* full-screen room with the car in its centre (before the layout's background, which is transparent where the
   room shows). The original turns the view about the car (YRot = time / Spin, 0x4e9ff0); the camera stands at
   -(X, Y, Z) of the room parameters (world translation), here mirrored in z like the models. */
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
    /* turning views: a 35 % wider view than the original's 4:3 framing, so the car's bottom is not cut while it
       turns on the 16:9 screen (user, 2026-12-11; moving the camera back put it behind the garage pillars) */
    float fov = s_rp.fov;
    if (s_rp.spin != 0) fov = 2.0f * atanf(1.35f * tanf(fov * 0.5f * 3.14159265f / 180.0f)) * 180.0f / 3.14159265f;
    float eye[3] = {ex * cy + ez * sy, ey, -ex * sy + ez * cy};
    float dx = -sy, dz = -cy;                                         /* looks at the room centre, level */
    float pitch = s_rp.xrot;
    float at[3] = {eye[0] + dx * cosf(pitch), eye[1] + sinf(pitch), eye[2] + dz * cosf(pitch)};
    float up[3] = {0, 1, 0};
    float view[16], proj[16], mm[16];
    mat_lookat(view, eye, at, up);
    mat_persp(proj, fov, (float)SCR_W / SCR_H, 0.3f, 120.0f);
    sceGuViewport(2048, 2048, SCR_W, SCR_H);
    sceGuScissor(0, 0, SCR_W, SCR_H);
    sceGuSetMatrix(GU_PROJECTION, (ScePspFMatrix4 *)proj);
    sceGuSetMatrix(GU_VIEW, (ScePspFMatrix4 *)view);
    gu_3d_state();
    mat_identity(mm);
    sceGuSetMatrix(GU_MODEL, (ScePspFMatrix4 *)mm);
    sceGuDisable(GU_ALPHA_TEST);
    sceGuDisable(GU_CULL_FACE);   /* the rooms are seen from inside and not consistently wound */
    /* the room's opaque part, then the car, then the room's light casts and glass */
    float fwd[3] = {at[0] - eye[0], at[1] - eye[1], at[2] - eye[2]};
    room_planes(eye, fwd, fov, (float)SCR_W / SCR_H);
    s_rvused = 0;
    const Batch *b = s_room.batches;
    int nb = s_room.lod_count[0], nop = 0;
    while (nop < nb && !(b[nop].flags & BATCH_BLEND)) nop++;
    sceGuDisable(GU_BLEND);
    sceGuDepthMask(GU_FALSE);
    room_draw(0, nop, 0);
    if (car) {
        mat_identity(mm);
        float c = cosf(cyaw), sn = sinf(cyaw);
        mm[0] = c; mm[2] = -sn; mm[8] = sn; mm[10] = c;
        /* floor shadow: the original projects FESH of Render/common.fsh (black, alpha 187) over the car's box
           footprint onto the room (0x4e9d82: texture matrix 1 / (2 half x), 1 / (2 half z), offset 0.5). Here the
           race shadow's SHAD texture (rounded corners, soft rim; user's choice) on a quad on the floor under the
           car, untextured black if it is missing */
        mm[13] = 0.015f;
        sceGuSetMatrix(GU_MODEL, (ScePspFMatrix4 *)mm);
        static Vert sq[6] __attribute__((aligned(16)));
        const TexRec *shad = fx_tex(TFX_SHAD);
        const float x0 = s_box[0], x1 = s_box[1], z0 = s_box[2], z1 = s_box[3];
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
        mm[13] = -s_miny;
        sceGuSetMatrix(GU_MODEL, (ScePspFMatrix4 *)mm);
        draw_model(&s_m, 1);
        mat_identity(mm);
        sceGuSetMatrix(GU_MODEL, (ScePspFMatrix4 *)mm);
    }
    sceGuDepthMask(GU_TRUE);
    sceGuEnable(GU_BLEND);
    sceGuDisable(GU_ALPHA_TEST);
    room_draw(nop, nb, 1);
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
    gu_3d_state();

    draw_model(&s_m, 1);
    sceGuDepthMask(GU_FALSE);
    gu_2d_state();
}
