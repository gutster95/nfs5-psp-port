/* 3D car in the front end (FE 3DCar controls: dealer, garage, used cars, quick race car selection, factory
 * driver, car compare). The original shows the selected car turning in its paint; here the converted race
 * model (LOD 0, the catalogue variant's body style) is drawn with the GE into the control's rectangle.
 * One model is cached; it is freed before a race is loaded. */
#include <stdio.h>
#include <string.h>
#include <math.h>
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

void car3d_free(void) {
    if (s_loaded) car_free(&s_m);
    s_loaded = 0;
    s_key[0] = 0;
}

static int load(const char *base, const char *model, int style) {
    char key[64], p[320], m[32];
    snprintf(m, sizeof(m), "%s", model);
    for (char *c = m; *c; c++) if (*c >= 'A' && *c <= 'Z') *c += 32;
    snprintf(key, sizeof(key), "%s/%d", m, style);
    if (s_loaded && !strcmp(key, s_key)) return 0;
    car3d_free();
    snprintf(p, sizeof(p), "%sdata/cars/%s_s%d.car", base, m, style);
    SceUID fd = style > 0 ? sceIoOpen(p, PSP_O_RDONLY, 0) : -1;
    if (fd >= 0) sceIoClose(fd);
    else snprintf(p, sizeof(p), "%sdata/cars/%s.car", base, m);
    if (car_load(&s_m, p)) return -1;
    s_loaded = 1;
    snprintf(s_key, sizeof(s_key), "%s", key);
    s_paint = 0;   /* force a new CLUT */
    return 0;
}

void car3d_draw(const char *base, const char *model, int style, uint32_t paint, int x, int y, int w, int h,
                float angle) {
    if (!model || !model[0] || w <= 0 || h <= 0) return;
    if (load(base, model, style)) return;
    paint |= 0xFF000000u;
    if (paint != s_paint) {
        car_make_clut(&s_m, paint, s_clut);
        sceKernelDcacheWritebackRange(s_clut, sizeof(s_clut));
        s_paint = paint;
    }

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

    const Batch *b = s_m.batches + s_m.lod_first[0];
    int n = s_m.lod_count[0];
    for (int pass = 0; pass < 2; pass++) {
        if (pass == 0) { sceGuDisable(GU_BLEND); sceGuDepthMask(GU_FALSE); }
        else { sceGuEnable(GU_BLEND); sceGuEnable(GU_ALPHA_TEST); sceGuDepthMask(GU_TRUE); }
        for (int i = 0; i < n; i++) {
            if (((b[i].flags & BATCH_BLEND) != 0) != pass) continue;
            if (pass == 0) {
                if (b[i].flags & BATCH_CUTOUT) sceGuEnable(GU_ALPHA_TEST);
                else sceGuDisable(GU_ALPHA_TEST);
            }
            const TexRec *t = (b[i].page >= 0 && b[i].page < s_m.npages) ? s_m.pages[b[i].page] : NULL;
            if (t) {
                sceGuEnable(GU_TEXTURE_2D);
                const void *pal = (t->flags & TEX_PAINT) && (b[i].flags & BATCH_PAINT) ? (const void *)s_clut : (const void *)t->pal;
                sceGuClutLoad(32, pal);
                sceGuTexImage(0, t->w, t->h, t->w, tex_pixels(t));
                sceGuTexFlush();
            } else sceGuDisable(GU_TEXTURE_2D);
            sceGuDrawArray(GU_TRIANGLES, GU_TEXTURE_32BITF | GU_COLOR_8888 | GU_VERTEX_32BITF | GU_TRANSFORM_3D,
                           b[i].count, NULL, s_m.verts + b[i].first);
        }
    }
    sceGuDepthMask(GU_FALSE);

    /* back to the front end's 2D state */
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
