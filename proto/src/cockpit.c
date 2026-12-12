/* The driver's view (camera mode 1, BumperCam2): the player's car seen from the driver's eye, drawn after the
 * scene with its own depth range (near plane 5 cm: the dash and the steering wheel are closer than the scene's
 * near plane). Body of LOD 0 without the window glass and the wheels, then the cockpit batches (interior, the
 * driver's arms and hands); part 5 turns with the steering about the steering column. */
#include <string.h>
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
    /* the scene's projection with a near plane of 5 cm and a far plane of 20 m */
    float pr[16];
    memcpy(pr, proj_scene, sizeof(pr));
    const float n = 0.05f, f = 20.0f;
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
    for (int pass = 0; pass < 2; pass++) {
        if (pass == 0) { sceGuDisable(GU_BLEND); sceGuDepthMask(GU_FALSE); }
        else { sceGuEnable(GU_BLEND); sceGuDisable(GU_ALPHA_TEST); sceGuDepthMask(GU_TRUE); }   /* soft rims */
        for (int set = 0; set < 2; set++) {
            const Batch *b = m->batches + (set ? m->int_first : m->lod_first[0]);
            int nb = set ? (int)m->int_count : (int)m->lod_count[0];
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
                const Vert *vb = (ck->dverts && b[i].first < m->ndeform) ? ck->dverts : m->verts;
                sceGuDrawArray(GU_TRIANGLES, GU_TEXTURE_32BITF | GU_COLOR_8888 | GU_VERTEX_32BITF | GU_TRANSFORM_3D,
                               b[i].count, NULL, vb + b[i].first);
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
    sceGuDepthMask(GU_FALSE);
    if (ck->dim) sceGuDisable(GU_LIGHTING);
    sceGuDisable(GU_BLEND);
    sceGuEnable(GU_ALPHA_TEST);
    sceGuEnable(GU_TEXTURE_2D);
    sceGuEnable(GU_FOG);
    float id[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    sceGuSetMatrix(GU_MODEL, (ScePspFMatrix4 *)id);
}
