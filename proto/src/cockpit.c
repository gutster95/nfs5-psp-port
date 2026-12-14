/* The driver's view (camera mode 1, BumperCam2): the player's car seen from the driver's eye, drawn after the
 * scene with its own depth range (near plane 5 cm: the dash and the steering wheel are closer than the scene's
 * near plane). Body of LOD 0 without the window glass and the wheels, then the cockpit batches (interior, the
 * driver's arms and hands); part 5 turns with the steering about the steering column. */
#include <string.h>
#include <stdlib.h>
#include <malloc.h>
#include <math.h>
#include <pspkernel.h>
#include <pspgu.h>
#include "engine.h"
#include "cockpit.h"

/* steering wheel turn at full lock: the hands' frames sweep about 110 degrees of rim (356: left hand from -41 to
   +70 degrees about the wheel centre) */
#define WHEEL_LOCK 0.96f

static void mul(float *o, const float *a, const float *b) {   /* column major o = a * b */
    float r[16];
    for (int c = 0; c < 4; c++)
        for (int k = 0; k < 4; k++)
            r[c * 4 + k] = a[k] * b[c * 4] + a[4 + k] * b[c * 4 + 1] + a[8 + k] * b[c * 4 + 2] + a[12 + k] * b[c * 4 + 3];
    memcpy(o, r, sizeof(r));
}

/* rotation by ang about the axis (0, sin tilt, cos tilt) through the pivot p */
static void steer_matrix(float *o, const float *p, float tilt, float ang) {
    float ax = 0, ay = sinf(tilt), az = cosf(tilt);
    float c = cosf(ang), s = sinf(ang), t = 1 - c;
    float R[16] = {t * ax * ax + c, t * ax * ay + s * az, t * ax * az - s * ay, 0,
                   t * ax * ay - s * az, t * ay * ay + c, t * ay * az + s * ax, 0,
                   t * ax * az + s * ay, t * ay * az - s * ax, t * az * az + c, 0,
                   0, 0, 0, 1};
    for (int k = 0; k < 3; k++)
        R[12 + k] = p[k] - (R[k] * p[0] + R[4 + k] * p[1] + R[8 + k] * p[2]);
    memcpy(o, R, sizeof(R));
}

/* hands: the converter keeps the steering frames HAND_F (car_model.HAND_FRAMES) of the original's 0..9 sweep as
   batch sets pad[0] = 1..5 with the same triangles. Drawing only the nearest set left the arms standing still on
   small steering moves while the wheel turned (user, PSP, 2026-12-14): the two sets around the steering frame are
   blended per vertex into a buffer (double-buffered: the GE reads the previous frame's while this one is built). */
int g_cockpit_skip;   /* autotest `ckskip N`: 1 body set, 2 interior set left out (finding z-fights) */

static const float HAND_F[5] = {0, 2, 4.5f, 7, 9};
static Vert *s_hand_buf[2];
static int s_hand_cap, s_hand_flip;

static const Vert *hands_blend(const CarModel *m, const Batch *b, int nb, float frame, int *first_set) {
    int k = 0;
    while (k < 3 && frame > HAND_F[k + 1]) k++;
    float t = (frame - HAND_F[k]) / (HAND_F[k + 1] - HAND_F[k]);
    if (t < 0) t = 0;
    if (t > 1) t = 1;
    *first_set = k + 1;
    /* batches of set k+1 and k+2 in order; they must pair up with equal counts */
    int ia[64], ib[64], na = 0, nbb = 0, total = 0;
    for (int i = 0; i < nb; i++) {
        if (b[i].pad[0] == k + 1 && na < 64) { ia[na++] = i; total += b[i].count; }
        else if (b[i].pad[0] == k + 2 && nbb < 64) ib[nbb++] = i;
    }
    if (na != nbb || !na) return NULL;
    for (int j = 0; j < na; j++) if (b[ia[j]].count != b[ib[j]].count) return NULL;
    if (total > s_hand_cap) {
        for (int q = 0; q < 2; q++) { free(s_hand_buf[q]); s_hand_buf[q] = memalign(16, total * sizeof(Vert)); }
        s_hand_cap = (s_hand_buf[0] && s_hand_buf[1]) ? total : 0;
        if (!s_hand_cap) return NULL;
    }
    s_hand_flip ^= 1;
    Vert *o = s_hand_buf[s_hand_flip], *w = o;
    for (int j = 0; j < na; j++) {
        const Vert *a = m->verts + b[ia[j]].first, *c = m->verts + b[ib[j]].first;
        for (uint32_t v = 0; v < b[ia[j]].count; v++, w++) {
            *w = a[v];
            w->x = a[v].x + (c[v].x - a[v].x) * t;
            w->y = a[v].y + (c[v].y - a[v].y) * t;
            w->z = a[v].z + (c[v].z - a[v].z) * t;
        }
    }
    sceKernelDcacheWritebackRange(o, total * sizeof(Vert));
    return o;
}

static void bind(const CarModel *m, const Batch *b, const uint32_t *clut, const TexRec *decal) {
    const TexRec *t = (b->flags & BATCH_DECAL) ? decal : (b->page >= 0 && b->page < m->npages) ? m->pages[b->page] : NULL;
    if (b->flags & BATCH_DECAL) clut = NULL;
    if (!t) { sceGuDisable(GU_TEXTURE_2D); return; }
    sceGuEnable(GU_TEXTURE_2D);
    const uint32_t *p = batch_clut(t, b->flags, clut);
    sceGuClutLoad(32, p ? (const void *)p : (const void *)t->pal);
    sceGuTexImage(0, t->w, t->h, t->w, tex_pixels(t));
    sceGuTexFlush();
}

void cockpit_draw(const Cockpit *ck, const float *proj_scene) {
    const CarModel *m = ck->model;
    if (!m) return;
    /* the scene's projection with a near plane of 5 cm (10 cm cut the Boxster's roof lining) and a far plane of
       10 m (was 20 m; the car is shorter, 16-bit depth) */
    float pr[16];
    memcpy(pr, proj_scene, sizeof(pr));
    const float n = 0.05f, f = 10.0f;
    pr[10] = (f + n) / (n - f);
    pr[14] = 2 * f * n / (n - f);
    sceGuSetMatrix(GU_PROJECTION, (ScePspFMatrix4 *)pr);
    sceGuClearDepth(0);
    sceGuClear(GU_DEPTH_BUFFER_BIT);
    sceGuEnable(GU_DEPTH_TEST);
    sceGuDisable(GU_FOG);
    sceGuShadeModel(GU_SMOOTH);
    sceGuTexMode(GU_PSM_T8, 0, 0, 1);
    sceGuClutMode(GU_PSM_8888, 0, 0xff, 0);
    sceGuTexFunc(GU_TFX_MODULATE, GU_TCC_RGBA);
    sceGuTexFilter(GU_LINEAR, GU_LINEAR);
    sceGuTexWrap(GU_REPEAT, GU_REPEAT);
    sceGuAlphaFunc(GU_GREATER, 0x80, 0xff);
    if (ck->dim) {   /* night: vertex colours x ambient light (no lights enabled, so no normals needed) */
        sceGuEnable(GU_LIGHTING);
        for (int l = 0; l < 4; l++) sceGuDisable(GU_LIGHT0 + l);
        sceGuAmbient(0xFF000000u | ck->dim);
        sceGuColorMaterial(GU_AMBIENT);
    }
    float sm[16], loc[16];
    int have_steer = 0;
    /* hand frames 1..5 sweep the steering from full left to full right (steer +1 = left); the wheel model turns
       with -steer (checked on the PSP by the user, 2026-12-06) */
    float steer = -ck->steer;
    float sf = (1.0f - ck->steer) * 2.0f;
    int hand_frame = 1 + (int)(sf + 0.5f);
    if (hand_frame < 1) hand_frame = 1;
    if (hand_frame > 5) hand_frame = 5;
    /* blended hands: steering frame 4.5 (1 - steer), the wheel model turns linearly with it */
    const Vert *hands = hands_blend(m, m->batches + m->int_first, (int)m->int_count, 4.5f * (1.0f - ck->steer),
                                    &hand_frame);
    for (int pass = 0; pass < 2; pass++) {
        if (pass == 0) { sceGuDisable(GU_BLEND); sceGuDepthMask(GU_FALSE); }
        else { sceGuEnable(GU_BLEND); sceGuDisable(GU_ALPHA_TEST); sceGuDepthMask(GU_TRUE); }   /* soft rims */
        for (int set = 0; set < 2; set++) {
            const Batch *b = m->batches + (set ? m->int_first : m->lod_first[0]);
            int nb = set ? (int)m->int_count : (int)m->lod_count[0];
            if (g_cockpit_skip & (1 << set)) continue;
            /* the body set is pushed back in depth (viewport Z centre, GE 0x47; about 2 cm at the dash): the hood /
               cowl edge lies almost on the dash top and z-fought with it as a dashed black line along the
               windscreen base (user, PSP, 2026-12-14) */
            sceGuSendCommandf(71, set ? 32767.0f : 32767.0f - 48.0f);
            int cur = -1;
            for (int i = 0; i < nb; i++) {
                if (((b[i].flags & BATCH_BLEND) != 0) != pass) continue;
                if (b[i].flags & (BATCH_WINDOW | BATCH_DRIVER | (ck->roof_down ? BATCH_ROOF_UP : BATCH_ROOF_DOWN))) continue;
                if (b[i].pad[0] && b[i].pad[0] != hand_frame) continue;   /* hands: the steering frame only */
                if (!set && b[i].part >= 1 && b[i].part <= 4) continue;   /* wheels are not seen from inside */
                int part = b[i].part >= 5 && b[i].part <= 7 ? b[i].part : 0;
                if (part != cur && (part == 6 || part == 7)) {
                    /* gauge needle: turned about the dial's axis from its modelled rest angle to the dial angle */
                    float tilt, nm[16];
                    int16_t rest;
                    memcpy(&tilt, &b[i].pad2, 4);
                    memcpy(&rest, &b[i].pad[1], 2);
                    float ang = (ck->gauge_a[part - 6] - (float)rest) * (3.14159265f / 180.0f);
                    steer_matrix(loc, &b[i].px, tilt, ang);
                    mul(nm, ck->m, loc);
                    sceGuSetMatrix(GU_MODEL, (ScePspFMatrix4 *)nm);
                    cur = part;
                }
                if (part != cur) {
                    if (part == 5) {
                        if (!have_steer) {
                            float tilt;
                            memcpy(&tilt, &b[i].pad2, 4);
                            steer_matrix(loc, &b[i].px, tilt, steer * WHEEL_LOCK);
                            mul(sm, ck->m, loc);
                            have_steer = 1;
                        }
                        sceGuSetMatrix(GU_MODEL, (ScePspFMatrix4 *)sm);
                    } else sceGuSetMatrix(GU_MODEL, (ScePspFMatrix4 *)ck->m);
                    cur = part;
                }
                if (pass == 0) {
                    if (b[i].flags & BATCH_CUTOUT) sceGuEnable(GU_ALPHA_TEST); else sceGuDisable(GU_ALPHA_TEST);
                }
                if ((b[i].flags & BATCH_DECAL) && !ck->decal) continue;
                bind(m, &b[i], ck->clut, ck->decal);
                const Vert *src = (ck->dverts && b[i].first < m->ndeform) ? ck->dverts + b[i].first : m->verts + b[i].first;
                if (hands && set && b[i].pad[0]) {   /* blended copy: this batch's place among its set's batches */
                    uint32_t off = 0;
                    for (int j = 0; j < i; j++) if (b[j].pad[0] == b[i].pad[0]) off += b[j].count;
                    src = hands + off;
                }
                sceGuDrawArray(GU_TRIANGLES, GU_TEXTURE_32BITF | GU_COLOR_8888 | GU_VERTEX_32BITF | GU_TRANSFORM_3D,
                               b[i].count, NULL, src);
            }
        }
    }
    /* the windows: see-through, only their sphere-map reflection (the CarWindow material's layer) is added */
    if (ck->env_tex[0] && m->env) {
        const Batch *b = m->batches + m->lod_first[0];
        int nb = (int)m->lod_count[0], on = 0;
        for (int i = 0; i < nb; i++) {
            if ((b[i].flags & (BATCH_ENV | BATCH_WINDOW)) != (BATCH_ENV | BATCH_WINDOW)) continue;
            if (b[i].flags & (ck->roof_down ? BATCH_ROOF_UP : BATCH_ROOF_DOWN)) continue;
            const EnvVert *ev = m->env;
            if (ck->dverts && b[i].first < m->ndeform) {
                if (!ck->denv) continue;
                ev = ck->denv;
            }
            if (b[i].pad2 + b[i].count > m->nenv) continue;
            const TexRec *t = ck->env_tex[(b[i].flags >> 12) & 3];
            if (!t) continue;
            if (!on) {
                on = 1;
                ScePspFVector3 r = {ck->cam_right[0], ck->cam_right[1], ck->cam_right[2]};
                ScePspFVector3 u = {ck->cam_up[0], ck->cam_up[1], ck->cam_up[2]};
                sceGuLight(0, GU_DIRECTIONAL, GU_DIFFUSE, &r);
                sceGuLight(1, GU_DIRECTIONAL, GU_DIFFUSE, &u);
                if (ck->dim) sceGuDisable(GU_LIGHTING);
                sceGuSetMatrix(GU_MODEL, (ScePspFMatrix4 *)ck->m);
                sceGuTexMapMode(GU_ENVIRONMENT_MAP, 0, 1);
                sceGuEnable(GU_TEXTURE_2D);
                sceGuEnable(GU_BLEND);
                sceGuBlendFunc(GU_ADD, GU_SRC_ALPHA, GU_FIX, 0, 0xFFFFFF);
                sceGuDisable(GU_ALPHA_TEST);
                sceGuDepthMask(GU_TRUE);
                sceGuAmbientColor(ck->dim ? 0x30FFFFFFu : 0x90FFFFFFu);   /* material colour: reflection strength */
            }
            sceGuClutLoad(32, t->pal);
            sceGuTexImage(0, t->w, t->h, t->w, tex_pixels(t));
            sceGuTexFlush();
            sceGuDrawArray(GU_TRIANGLES, GU_NORMAL_8BIT | GU_VERTEX_32BITF | GU_TRANSFORM_3D, b[i].count, NULL,
                           ev + b[i].pad2);
        }
        if (on) {
            sceGuTexMapMode(GU_TEXTURE_COORDS, 0, 1);
            sceGuBlendFunc(GU_ADD, GU_SRC_ALPHA, GU_ONE_MINUS_SRC_ALPHA, 0, 0);
            sceGuAmbientColor(0xFFFFFFFFu);
            if (ck->dim) sceGuEnable(GU_LIGHTING);
        }
    }
    sceGuSendCommandf(71, 32767.0f);
    sceGuDepthMask(GU_FALSE);
    if (ck->dim) sceGuDisable(GU_LIGHTING);
    sceGuDisable(GU_BLEND);
    sceGuEnable(GU_ALPHA_TEST);
    sceGuEnable(GU_TEXTURE_2D);
    sceGuEnable(GU_FOG);
    float id[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    sceGuSetMatrix(GU_MODEL, (ScePspFMatrix4 *)id);
}
